# reTerminal USB display protocol (v3, firmware 0.4.0)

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
| `10` | DRAW | see below | ACK with `{"refresh":n,"ms":n,"blit_ms":n,"refresh_ms":n}` (`blit_ms`, `refresh_ms` since v2) |
| `11` | REFRESH | `mode u8` | ACK |
| `12` | CLEAR | none | ACK (white screen, full refresh) |
| `20` | LED | `on u8` | ACK |
| `21` | BUZZ | `hz u16, ms u16` (ms ≤ 5000) | ACK |
| `22` | SET_TIME | `unix_epoch u32` (UTC) | ACK |
| `23` | CONFIG | `full_every u16`, optional `offline_after_s u16`, optional `utc_offset_min i16` | ACK |

### DRAW payload

| Field | Size | Notes |
|---|---|---|
| x | 2 | must be a multiple of 8 |
| y | 2 | |
| w | 2 | |
| h | 2 | |
| mode | 1 | 0 auto, 1 full, 2 partial, 3 none (update buffer only) |
| flags | 1 | bit 0: data is PackBits-compressed; bit 1: 4-level grey (v3) |
| data | rest | 1 bpp, MSB first, **1 = black**, each row padded to whole bytes. Grey: 2 bpp, 4 pixels per byte, MSB first, **0 = black .. 3 = white** |

Auto mode does a partial refresh, except for the first draw after boot and
every `full_every` partials (default 10), which get a full refresh to clear
ghosting.

### Grey (v3)

A grey DRAW must cover the whole screen (0, 0, 800, 480) and always gets a
full grey refresh (`refresh` 4 in the ACK) unless mode is 3. While a grey
screen is up, the 1bpp framebuffer holds its threshold (levels 0-1 black,
2-3 white), and 1bpp region draws and the offline banner are merged into the
grey buffer and also get a grey refresh. A full-screen 1bpp draw or CLEAR
ends grey mode; the next refresh is then a full one.

## Device → host

| Type | Name | Payload |
|---|---|---|
| `80` | ACK | `status u8`, then optional UTF-8 text/JSON |
| `82` | INFO | JSON: fw, proto, model, mac, width, height, bpp, grey_levels (v3), max_payload |
| `83` | STATUS | JSON: uptime_ms, temp_c, humidity, battery_mv, rtc, rtc_valid, frames_drawn, crc_errors, partials_since_full, full_every, grey_active (v3), free_heap, free_psram |
| `84` | HELLO | INFO JSON, sent once at boot |
| `85` | ONLINE | none. Sent before handling the first valid frame after the offline banner was drawn, so the host can redraw |
| `90` | BUTTON | `key u8` (0 green, 1 middle, 2 left), `kind u8` (0 short, 1 long ≥ 1 s), `held_ms u16` |
| `91` | LOG | UTF-8 text, e.g. a fatal startup error |

ACK status codes: 0 ok, 1 bad CRC, 2 bad length, 3 unknown command, 4 bad
arguments, 5 decode error, 6 no memory.

## Offline banner

Off by default. When the host sets `offline_after_s` > 0 with CONFIG and then
sends no valid frame for that long, the device draws a black strip along the
bottom edge ("USB host offline since HH:MM", plus temperature and humidity)
with a partial refresh. The time is the RTC (UTC) plus `utc_offset_min`. The
daemon sets 60 s and pings every 15 s.
