# reTerminal USB display protocol (v6, firmware 0.5.3)

Transport: USB-C → CH340C → ESP32-S3 UART0, 1,000,000 baud, 8N1, no flow control. Measured on macOS: 921600 garbles (CH340C divisor error); 2,000,000 drops device-to-host bytes in the macOS driver; 1,000,000 passed 160/160 replies and 40/40 raw 48 KB uploads.
Open the port with DTR and RTS both asserted (or left at the driver default).
Deasserting them pulses EN through the auto-reset circuit and reboots the board.

## Framing

All integers are little-endian.

| Field | Size | Notes |
|---|---|---|
| sync | 2 | `A5 5A` |
| type | 1 | command or reply type |
| seq | 1 | host picks 1–255; replies echo it; unsolicited device frames use 0 |
| length | 4 | payload length, max 131072 |
| payload | length | |
| crc32 | 4 | IEEE CRC-32 (`zlib.crc32`) over type, seq, length and payload |

The host sends one request at a time and waits for its reply. Bytes outside a
valid frame (for example the ESP32 boot ROM log) are ignored by both sides.

## Host → device

| Type | Name | Payload | Reply |
|---|---|---|---|
| `01` | PING | none | ACK |
| `02` | INFO | none | `82` INFO (JSON) |
| `03` | STATUS | none | `83` STATUS (JSON) |
| `04` | FB_CRC | optional `which u8` (0 = 1bpp, 1 = grey) | ACK: `status u8`, `crc32 u32` of the 48000-byte 1bpp framebuffer (1 = black), or with `which` = 1 of the 96000-byte grey buffer. Since v2; grey since v3 |
| `10` | DRAW | see below | ACK with `{"refresh":n,"ms":n,"blit_ms":n,"refresh_ms":n}` (`blit_ms`, `refresh_ms` since v2). `refresh`: 1 full, 2 partial, 3 none, 4 grey, 5 area clean (v6), 6 grey window (v6). Status 7 (stale) for a refused XOR draw |
| `11` | REFRESH | `mode u8` | ACK |
| `12` | CLEAR | none | ACK (white screen, full refresh) |
| `20` | LED | `on u8`, optional `on_ms u16, off_ms u16, count u16` (v4: blink; count 0 = until changed) | ACK |
| `21` | BUZZ | `hz u16, ms u16` (ms ≤ 5000); v4: 1–64 such pairs play as a melody, hz 0 = rest | ACK |
| `22` | SET_TIME | `unix_epoch u32` (UTC) | ACK |
| `23` | CONFIG | `full_every u16`, optional `offline_after_s u16`, optional `utc_offset_min i16`. Persisted since v4 | ACK |
| `24` | SETTINGS | none (read) or a JSON object to merge (v4, see below) | `86` SETTINGS (JSON), or ACK status 4 with the reason |

### DRAW payload

| Field | Size | Notes |
|---|---|---|
| x | 2 | must be a multiple of 8 |
| y | 2 | |
| w | 2 | |
| h | 2 | |
| mode | 1 | 0 auto, 1 full, 2 partial, 3 none (update buffer only) |
| flags | 1 | bit 0: data is PackBits-compressed; bit 1: 4-level grey (v3); bit 2: XOR delta (v4); bit 3: data is a zlib stream (v5, not with bit 0) |
| crc32 | 4 | only with bit 2: CRC-32 of the whole buffer after applying the delta |
| data | rest | 1 bpp, MSB first, **1 = black**, each row padded to whole bytes. Grey: 2 bpp, 4 pixels per byte, MSB first, **0 = black .. 3 = white**, `w / 4` bytes per row |

Auto mode does a partial refresh, except for the first draw after boot and
when ghosting is due to be cleaned. Since v4 the device counts partials per
80x80 screen cell; a cell that has had `full_every` of them (default 10) is
worn. With `adaptive` on (the default) the budget halves below 10 °C, partials
stop below 0 °C, and full refreshes use the controller's slower full-range
waveform below 10 °C.

Since v6 a worn cell gets an **area clean**: the full waveform on the cells
the draw touches only, so the rest of the panel does not flash (`refresh` 5).
Areas over half the screen get a whole-screen full refresh instead. With
`clean_delay_s` set (default 10) the draw first goes out as a partial and the
clean waits until no refresh has happened for that long (`clean_pending` in
STATUS). It happens at once when a cell reaches twice the budget, when the
device is offline (it may sleep first), below 0 °C, or with `clean_delay_s` 0.
Mode 1 (full) always refreshes the whole screen.

### XOR draws (v4)

With flag bit 2 the data is XORed into the current buffer (the 1bpp
framebuffer, or the grey buffer for a grey draw) instead of replacing it. A
host that knows what the device holds sends only `new ^ old`, which is mostly
zeros and compresses to almost nothing. The device checks the CRC-32 of the
resulting buffer (the 48000-byte framebuffer, or the 96000-byte grey buffer)
against the one in the header; on a mismatch it undoes the XOR and replies
status 7 (stale). The host should then send a plain draw. A grey XOR draw
needs a grey screen up (else stale).

### Grey (v3)

A grey DRAW always gets the full grey waveform (`refresh` 4) unless mode is 3.
Before v6 it must cover the whole screen. Since v6 it may be a region (`x` and
`w` multiples of 8): when the panel already shows the grey buffer, only that
window is refreshed (`refresh` 6) and the rest of the panel stays still;
otherwise (after boot, coming from black-and-white, after a mode 3 draw) the
whole screen is. A grey region on a black-and-white screen turns the rest of
the screen grey too. While a grey screen is up, the 1bpp framebuffer holds its
threshold (levels 0-1 black, 2-3 white), and 1bpp region draws and the
offline banner are merged into the grey buffer and refresh their own window
(v6). A full-screen 1bpp draw or CLEAR ends grey mode; the next refresh is
then a full one.

## Device → host

| Type | Name | Payload |
|---|---|---|
| `80` | ACK | `status u8`, then optional UTF-8 text/JSON |
| `82` | INFO | JSON: fw, proto, model, mac, width, height, bpp, grey_levels (v3), max_payload; v4: features, reset_reason, wake, boot_count; v5: feature `zlib`; v6: features `area_clean`, `grey_region` |
| `83` | STATUS | JSON: uptime_ms, temp_c, humidity, battery_mv, rtc, rtc_valid, frames_drawn, crc_errors, partials_since_full, full_every, grey_active (v3), free_heap, free_psram; v4: temp_offset, battery_pct, usb_power, usb_power_source, vbus, charging, ghost_max, panel_powered, clean_pending (v6), chip_temp_c, cpu_mhz (0.5.3), offline, offline_source, offline_error, sd_card, reset_reason |
| `84` | HELLO | INFO JSON, sent once at boot (also after each deep-sleep wake) |
| `85` | ONLINE | none. Sent before handling the first valid frame after the device put its own content on the panel (offline mode, or the boot screen), so the host can redraw |
| `86` | SETTINGS | JSON, secrets redacted (v4) |
| `90` | BUTTON | `key u8` (0 green, 1 middle, 2 left; for combo a bitmask), `kind u8`, `held_ms u16` |
| `91` | LOG | UTF-8 text, e.g. a fatal startup error or an offline-mode failure |

ACK status codes: 0 ok, 1 bad CRC, 2 bad length, 3 unknown command, 4 bad
arguments, 5 decode error, 6 no memory, 7 stale (v4).

### Button kinds

Before v4 only 0 and 1 exist. Since v4 the buttons are polled and sent by a
separate task, so events arrive even while a refresh is in progress.

| kind | Name | When |
|---|---|---|
| 0 | short | released before 1 s |
| 1 | long | released after ≥ 1 s |
| 2 | double | a second short press of the same key within 400 ms (replaces its short) |
| 3 | hold | once, at 1 s while still held |
| 4 | repeat | every 300 ms after hold, while held |
| 5 | combo | two or more keys held together, sent when all are released; key = bitmask (bit 0 green, 1 middle, 2 left). Their own events are not sent |

The green + left combo also makes the device do a full refresh by itself
(setting `local_buttons`).

## Settings (v4)

SETTINGS with a JSON object merges it into the device settings and stores
them in NVS. All values are checked before any is applied; an unknown key or
a bad value is refused with status 4 and a message. An empty payload reads
them. `{"factory_reset": true}` restores the defaults.

| Key | Default | Meaning |
|---|---|---|
| `full_every` | 10 | partials per screen cell before a full refresh (also CONFIG) |
| `offline_after_s` | 0 | go offline after this long without a valid frame; 0 = never (also CONFIG) |
| `utc_offset_min` | 0 | local time for the offline clock (also CONFIG) |
| `temp_offset` | 0 | added to the SHT40 reading (it sits near the ESP32 and reads warm) |
| `sleep` | `battery` | deep sleep while offline: `battery` (only without USB power), `always`, `never` |
| `offline_source` | `auto` | `auto` (wifi if configured, else sd if /slides has images, else clock), `clock`, `sd`, `wifi` |
| `clock` | true | the offline banner shows the time and sensors, updated each minute (every 15 min on a grey screen) |
| `clock_full_every` | 60 | banner partial refreshes before a full one |
| `local_buttons` | true | green + left combo = full refresh |
| `adaptive` | true | temperature-aware refresh policy (above) |
| `partial_temp`, `full_temp` | 0 | waveform override: forced temperature 1–127, -1 = controller sensor, 0 = driver default (110 partial, 90 full) |
| `clean_delay_s` | 10 | worn cells: partial first, area clean after this many quiet seconds; 0 = clean at once (v6) |
| `cpu_mhz` | 240 | CPU clock: 80, 160 or 240. Serial and SPI timing are unaffected; Wi-Fi fetches run at 240 and return to this afterwards (0.5.3) |
| `panel_idle_ms` | 3000 | turn the panel's high voltage off this long after a partial; 0 = keep on (the next partial is then ~150 ms faster) |
| `slide_s` | 300 | SD slideshow interval |
| `sd_log_s` | 0 | append temperature, humidity, battery and power state to `/log.csv` on the card every N s; 0 = off |
| `wifi_ssid`, `wifi_pass` | | network for the Wi-Fi offline mode; the password reads back as `wifi_pass_set` |
| `trmnl_url`, `trmnl_key` | | BYOS server (http only) and device API key; the key reads back as `trmnl_key_crc` (CRC-32, hex) |

## Frame persistence (v4)

The device saves its framebuffer (PackBits-compressed, in LittleFS) once
content has been stable for 15 s. At boot it loads the frame instead of
drawing the boot screen: the panel keeps its picture without power, so
nothing needs redrawing, and FB_CRC matches what the host last sent. The
first draw after boot is a full refresh. The boot screen appears only when no
frame is saved (first boot after flashing), and then ONLINE tells the host.

## Offline mode

Off by default. When `offline_after_s` > 0 and the host sends no valid frame
for that long, the device takes over the screen. Since v4 the setting
persists, so a device booted on battery with no host goes offline by itself.
The daemon sets 60 s and pings every 15 s.

- **clock**: a black strip along the bottom edge: "Host offline since HH:MM"
  on the left; the time, temperature, humidity and (on battery) charge on the
  right, redrawn each minute with a partial refresh of the strip. Times are
  the RTC (UTC) plus `utc_offset_min`.
- **sd**: shows `/slides/*.png|bmp` from the microSD card in name order,
  every `slide_s`. Left = previous, other keys = next.
- **wifi**: polls `trmnl_url/api/display` as the TRMNL device would (same MAC
  and API key as the host bridge), downloads and shows the image when the
  filename changes, and waits the server's refresh rate. Any key fetches now.
  `.local` server names are resolved over mDNS. On failure it shows the clock
  banner and retries within 5 minutes.

Pictures (PNG of any bit depth, or uncompressed 1-bit BMP) are centred without
scaling; black-and-white ones go out as 1bpp, others as 4-level grey.

**Deep sleep.** With `sleep` = `battery` and no USB power, or `always`, the
device sleeps between steps with the panel unpowered (the panel's RST line
switches its supply). It wakes on its timer or any key. With USB power present
it listens 1.5 s after each wake: a host frame ends offline mode. A host can
also wake it at once by resetting it (EN pulse through the CH340C's DTR/RTS
auto-reset circuit: DTR off, RTS on for 100 ms, then both back on), which the
daemon does when the device does not answer.

**USB power** comes from the SY6974B charger (I2C1, GPIO39/40, 0x6B) where
fitted. Boards without it (status `usb_power_source` = `uart_rx`) read the
UART RX line instead: the CH340C runs from USB 5 V, so the line idles high
only with USB plugged in.

When the host returns, the device sends ONLINE before replying to its first
frame.
