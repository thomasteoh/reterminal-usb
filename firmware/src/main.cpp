// reTerminal E1001 USB-serial display firmware
//
// The host renders; the device draws, reports buttons and sensors, and when
// the host goes away it can carry on by itself (clock, SD slideshow, Wi-Fi
// TRMNL client) and deep-sleep on battery. See ../PROTOCOL.md.

#include "app.h"
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <esp32s3/rom/miniz.h>

uint32_t lastHostMs = 0;
static bool onlinePending = false;  // tell the host its screen was replaced, at its next frame
RTC_NOINIT_ATTR static uint32_t bootMagic, bootCount;

static inline uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static inline uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

void deviceDrew() {
  onlinePending = true;
  setHostStale(true);
}

static const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power_on";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt_watchdog";
    case ESP_RST_TASK_WDT: return "task_watchdog";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "unknown";
  }
}
static const char *wakeCause() {
  switch (esp_sleep_get_wakeup_cause()) {
    case ESP_SLEEP_WAKEUP_TIMER: return "timer";
    case ESP_SLEEP_WAKEUP_EXT1: return "button";
    case ESP_SLEEP_WAKEUP_UNDEFINED: return "none";
    default: return "other";
  }
}

static String infoJson() {
  String s = "{\"fw\":\"" FW_VERSION "\",\"proto\":";
  s += PROTO_VERSION;
  s += ",\"model\":\"reterminal_e1001\",\"mac\":\"" + WiFi.macAddress() + "\"";
  s += ",\"width\":" + String(W) + ",\"height\":" + String(H) + ",\"bpp\":1,\"grey_levels\":4";
  s += ",\"max_payload\":" + String(MAX_PAYLOAD);
  s += ",\"features\":[\"grey\",\"xor\",\"gestures\",\"melody\",\"led_pattern\",\"settings\",\"persist\","
       "\"offline_clock\",\"deep_sleep\",\"wifi_trmnl\",\"sd\",\"zlib\",\"area_clean\",\"grey_region\"]";
  s += ",\"reset_reason\":\"" + String(resetReason()) + "\",\"wake\":\"" + String(wakeCause()) + "\"";
  s += ",\"boot_count\":" + String(bootCount) + "}";
  return s;
}

static String statusJson() {
  float t = NAN, rh = NAN;
  bool sht = readSht40(t, rh);
  struct tm tmv;
  bool rtcValid = false;
  bool rtc = readRtc(tmv, rtcValid);
  char ts[32] = "";
  if (rtc) strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &tmv);
  uint32_t mv = readBatteryMv();
  Charger ch = readCharger();
  String s = "{\"uptime_ms\":" + String(millis());
  s += ",\"temp_c\":" + (sht ? String(t, 2) : String("null"));
  s += ",\"humidity\":" + (sht ? String(rh, 1) : String("null"));
  s += ",\"chip_temp_c\":" + String(temperatureRead(), 1);
  s += ",\"cpu_mhz\":" + String(getCpuFrequencyMhz());
  s += ",\"temp_offset\":" + String(cfg.tempOffset, 2);
  s += ",\"battery_mv\":" + String(mv) + ",\"battery_pct\":" + String(batteryPct(mv));
  if (ch.ok) {
    s += ",\"usb_power\":" + String(ch.pg || ch.vbus ? "true" : "false");
    s += ",\"vbus\":\"" + String(vbusName(ch.vbus)) + "\",\"charging\":\"" + String(chgName(ch.chg)) + "\"";
    char raw[8];
    snprintf(raw, sizeof(raw), "0x%02x", ch.raw);
    s += ",\"charger_raw\":\"" + String(raw) + "\"";
  } else {
    s += ",\"usb_power\":" + String(usbPowered() ? "true" : "false") + ",\"vbus\":null,\"charging\":null";
  }
  s += ",\"usb_power_source\":\"" + String(usbPowerSource()) + "\"";
  s += ",\"rtc\":" + (rtc ? "\"" + String(ts) + "\"" : String("null"));
  s += ",\"rtc_valid\":" + String(rtc && rtcValid ? "true" : "false");
  s += ",\"frames_drawn\":" + String(framesDrawn);
  s += ",\"crc_errors\":" + String(crcErrors);
  s += ",\"partials_since_full\":" + String(partialsSinceFull);
  s += ",\"ghost_max\":" + String(ghostMax());
  s += ",\"clean_pending\":" + String(cleanPending() ? "true" : "false");
  s += ",\"full_every\":" + String(cfg.fullEvery);
  s += ",\"grey_active\":" + String(greyActive ? "true" : "false");
  s += ",\"panel_powered\":" + String(panelPowered() ? "true" : "false");
  s += ",\"offline_after_s\":" + String(cfg.offlineAfterS);
  s += ",\"offline_shown\":" + String(offlineActive() ? "true" : "false");
  s += ",\"utc_offset_min\":" + String(cfg.utcOffsetMin);
  offlineStatus(s);
  s += ",\"reset_reason\":\"" + String(resetReason()) + "\"";
  s += ",\"free_heap\":" + String(ESP.getFreeHeap());
  s += ",\"free_psram\":" + String(ESP.getFreePsram()) + "}";
  return s;
}

// ---- DRAW -------------------------------------------------------------------
// zlib stream into exactly n bytes, with the ESP32-S3 ROM inflater. Its state
// (about 11 KB) is too big for the loop task's stack, so it lives on the heap.
static bool zlibDecode(const uint8_t *src, uint32_t srcLen, uint8_t *dst, uint32_t n) {
  static tinfl_decompressor *inf = nullptr;
  if (!inf && !(inf = (tinfl_decompressor *)malloc(sizeof(tinfl_decompressor)))) return false;
  tinfl_init(inf);
  size_t inLen = srcLen, outLen = n;
  tinfl_status st = tinfl_decompress(inf, src, &inLen, dst, dst, &outLen,
                                     TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  return st == TINFL_STATUS_DONE && outLen == n;
}

// With FLAG_XOR the data is XORed into the current buffer, and a CRC32 of the
// whole resulting buffer (1bpp canvas, or grey buffer for grey draws) follows
// the header. On mismatch the XOR is undone and the draw refused (ST_STALE):
// the host's idea of the screen was wrong, and it should send a plain draw.
static void handleDraw(uint8_t seq, const uint8_t *p, uint32_t len) {
  if (len < 10) return sendAck(seq, ST_BAD_LEN);
  int x = rd16(p), y = rd16(p + 2), w = rd16(p + 4), h = rd16(p + 6);
  uint8_t mode = p[8], flags = p[9];
  bool grey = flags & FLAG_GREY2, xorMode = flags & FLAG_XOR;
  bool fullScreen = x == 0 && y == 0 && w == W && h == H;
  if (w == 0 || h == 0 || x + w > W || y + h > H || (x % 8) != 0)
    return sendAck(seq, ST_BAD_ARGS, "region out of bounds or x not multiple of 8");
  if (grey && (w % 8) != 0) return sendAck(seq, ST_BAD_ARGS, "grey draws need a width multiple of 8");
  uint32_t hdrLen = xorMode ? 14 : 10;
  if (len < hdrLen) return sendAck(seq, ST_BAD_LEN);
  uint32_t expectCrc = xorMode ? rd32(p + 10) : 0;
  uint32_t need = grey ? (uint32_t)(w / 4) * h : (uint32_t)((w + 7) / 8) * h;
  const uint8_t *data = p + hdrLen;
  uint32_t dataLen = len - hdrLen;
  const uint8_t *bits;
  if ((flags & FLAG_PACKBITS) && (flags & FLAG_ZLIB)) return sendAck(seq, ST_BAD_ARGS, "packbits and zlib both set");
  if (flags & FLAG_PACKBITS) {
    if (!packbitsDecode(data, dataLen, pixBuf, need)) return sendAck(seq, ST_DECODE, "packbits");
    bits = pixBuf;
  } else if (flags & FLAG_ZLIB) {
    if (!zlibDecode(data, dataLen, pixBuf, need)) return sendAck(seq, ST_DECODE, "zlib");
    bits = pixBuf;
  } else {
    if (dataLen != need) return sendAck(seq, ST_BAD_LEN, "pixel data size");
    bits = data;
  }
  uint32_t t0 = millis();
  if (grey) {
    if (xorMode) {
      if (!greyActive) return sendAck(seq, ST_STALE, "no grey screen to xor");
      greyBlit(x, y, w, h, bits, true);
      if (fbCrc(true) != expectCrc) {
        greyBlit(x, y, w, h, bits, true);
        return sendAck(seq, ST_STALE, "grey buffer differs from host copy");
      }
    } else {
      // A grey region on a black-and-white screen: the rest becomes grey too.
      if (!greyActive && !fullScreen) canvasToGrey(0, 0, W, H);
      greyBlit(x, y, w, h, bits, false);
    }
    greyActive = true;
    greyToCanvas();
  } else {
    blitRegion(x, y, w, h, bits, xorMode);
    if (xorMode && fbCrc(false) != expectCrc) {
      blitRegion(x, y, w, h, bits, true);
      return sendAck(seq, ST_STALE, "framebuffer differs from host copy");
    }
    if (greyActive) {
      if (fullScreen) {  // a whole 1bpp screen ends grey mode; the driver then
        greyActive = false;  // needs a full refresh, so report one
        firstDraw = true;
      } else {
        canvasToGrey(x, y, w, h);
      }
    }
  }
  uint32_t t1 = millis();
  uint8_t used = refresh(mode, x, y, w, h);
  uint32_t t2 = millis();
  framesDrawn++;
  contentChanged(mode != MODE_NONE);
  if (mode != MODE_NONE && fullScreen) setHostStale(false);
  char msg[96];
  snprintf(msg, sizeof(msg), "{\"refresh\":%u,\"ms\":%lu,\"blit_ms\":%lu,\"refresh_ms\":%lu}", used,
           (unsigned long)(t2 - t0), (unsigned long)(t1 - t0), (unsigned long)(t2 - t1));
  sendAck(seq, ST_OK, msg);
}

static void handleFrame(uint8_t type, uint8_t seq, const uint8_t *p, uint32_t len) {
  switch (type) {
    case T_PING: sendFrame(T_ACK, seq, (const uint8_t *)"\0", 1); break;
    case T_INFO: sendText(T_INFO_R, seq, infoJson()); break;
    case T_STATUS: sendText(T_STATUS_R, seq, statusJson()); break;
    case T_FB_CRC: {
      uint32_t c = fbCrc(len >= 1 && p[0] == 1);
      uint8_t r[5] = {ST_OK, (uint8_t)c, (uint8_t)(c >> 8), (uint8_t)(c >> 16), (uint8_t)(c >> 24)};
      sendFrame(T_ACK, seq, r, 5);
      break;
    }
    case T_DRAW: handleDraw(seq, p, len); break;
    case T_REFRESH: {
      uint8_t mode = len >= 1 ? p[0] : MODE_FULL;
      uint8_t used = refresh(mode == MODE_NONE ? MODE_FULL : mode, 0, 0, W, H);
      char msg[24];
      snprintf(msg, sizeof(msg), "{\"refresh\":%u}", used);
      sendAck(seq, ST_OK, msg);
      break;
    }
    case T_CLEAR:
      greyActive = false;
      canvas->fillScreen(C_WHITE);
      refresh(MODE_FULL, 0, 0, W, H);
      contentChanged(true);
      setHostStale(false);
      sendAck(seq, ST_OK);
      break;
    case T_LED:  // on u8 [, on_ms u16, off_ms u16, count u16 (0 = forever)]
      if (len < 1) return sendAck(seq, ST_BAD_LEN);
      if (len >= 7 && p[0]) ledPattern(rd16(p + 1), rd16(p + 3), rd16(p + 5));
      else ledSet(p[0]);
      sendAck(seq, ST_OK);
      break;
    case T_BUZZ:  // (hz u16, ms u16) x 1..64
      if (len < 4 || len % 4 || len / 4 > 64) return sendAck(seq, ST_BAD_LEN);
      if (len == 4) buzzTone(rd16(p), rd16(p + 2));
      else buzzMelody(p, len / 4);
      sendAck(seq, ST_OK);
      break;
    case T_SET_TIME:
      if (len < 4) return sendAck(seq, ST_BAD_LEN);
      sendAck(seq, writeRtc((time_t)rd32(p)) ? ST_OK : ST_BAD_ARGS);
      break;
    case T_CONFIG:  // full_every u16 [, offline_after_s u16 [, utc_offset_min i16]]
      if (len < 2) return sendAck(seq, ST_BAD_LEN);
      cfg.fullEvery = max<uint16_t>(rd16(p), 1);
      if (len >= 4) cfg.offlineAfterS = rd16(p + 2);
      if (len >= 6) cfg.utcOffsetMin = (int16_t)rd16(p + 4);
      settingsSave();
      sendAck(seq, ST_OK);
      break;
    case T_SETTINGS: {  // empty: read; JSON object: merge, persist, read back
      String err;
      if (len && !settingsApplyJson(p, len, err)) return sendAck(seq, ST_BAD_ARGS, err.c_str());
      sendText(T_SETTINGS_R, seq, settingsJson());
      break;
    }
    default: sendAck(seq, ST_UNKNOWN);
  }
}

// Every valid frame from the host lands here.
void onFrame(uint8_t type, uint8_t seq, const uint8_t *p, uint32_t len) {
  lastHostMs = millis();
  offlineExit();
  if (onlinePending) {  // before the reply, so the host redraws first
    onlinePending = false;
    sendFrame(T_ONLINE, 0, nullptr, 0);
  }
  handleFrame(type, seq, p, len);
}

// ---- Setup / loop -----------------------------------------------------------
void setup() {
  if (bootMagic != 0xB007C0DE) { bootMagic = 0xB007C0DE; bootCount = 0; }
  bootCount++;
  hwInit();
  bool linkOk = linkInit();
  settingsLoad();
  applyCpuClock();
  // Task watchdog on the loop: 30 s covers the slowest refresh and a Wi-Fi
  // fetch; the panel busy-wait and the long loops feed it.
  esp_task_wdt_init(30, true);
  esp_task_wdt_add(nullptr);
  bool displayOk = displayInit();
  if (!linkOk || !displayOk) {
    esp_task_wdt_delete(nullptr);
    for (bool on = true;; on = !on) {  // cannot work without buffers: say so and blink
      ledSet(on);
      sendText(T_LOG, 0, "fatal: buffer allocation failed");
      delay(1000);
    }
  }
  buttonsInit();
  onlinePending = hostStale();
  sendText(T_HELLO, 0, infoJson());
  if (!offlineWakeCycle()) {
    // Normal boot. The panel keeps its picture without power, so restore the
    // framebuffer from flash instead of drawing over it; the next draw is a
    // full refresh. The boot screen is only for a device with no saved frame.
    if (!loadFrame()) {
      drawBootScreen();
      deviceDrew();
    }
  }
}

void loop() {
  esp_task_wdt_reset();
  linkPoll();
  if (cfg.offlineAfterS && !offlineActive() && millis() - lastHostMs > cfg.offlineAfterS * 1000UL) offlineEnter();
  offlineService();
  displayService();
  hwService();
  sdLogService();
  delay(1);
}
