// reTerminal E1001 USB-serial display firmware
//
// The device is a dumb framebuffer: the host renders, the device draws and
// reports buttons and sensors. See ../PROTOCOL.md for the wire format.

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <GxEPD2_4G_BW.h>  // panel driver with 4-level grey support; we keep our own canvas
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSans12pt7b.h>

#define FW_VERSION "0.4.0"
#define PROTO_VERSION 3  // 2: FB_CRC, timing fields in DRAW ACK; 3: 4-level grey

#ifndef LINK_BAUD
#define LINK_BAUD 1000000
#endif
#ifndef TX_CHUNK
#define TX_CHUNK 32
#endif
#ifndef TX_GAP_US
#define TX_GAP_US 200
#endif

// ---- Pins (Seeed E1001 V1.2 schematic) -------------------------------------
static const int PIN_EPD_SCK = 7, PIN_EPD_MOSI = 9, PIN_EPD_CS = 10;
static const int PIN_EPD_DC = 11, PIN_EPD_RST = 12, PIN_EPD_BUSY = 13;
static const int PIN_KEYS[3] = {3, 4, 5};  // green(right), middle, left; active-low
static const int PIN_LED = 6;              // active-low
static const int PIN_BUZZER = 45;
static const int PIN_I2C_SDA = 19, PIN_I2C_SCL = 20;
static const int PIN_BAT_ADC = 1, PIN_BAT_EN = 21;
static const uint8_t ADDR_SHT40 = 0x44, ADDR_RTC = 0x51;

static const int W = 800, H = 480;

// ---- Protocol -------------------------------------------------------------
enum : uint8_t {
  T_PING = 0x01, T_INFO = 0x02, T_STATUS = 0x03, T_FB_CRC = 0x04,
  T_DRAW = 0x10, T_REFRESH = 0x11, T_CLEAR = 0x12,
  T_LED = 0x20, T_BUZZ = 0x21, T_SET_TIME = 0x22, T_CONFIG = 0x23,
  // device -> host
  T_ACK = 0x80, T_INFO_R = 0x82, T_STATUS_R = 0x83, T_HELLO = 0x84, T_ONLINE = 0x85,
  T_EVENT_BUTTON = 0x90, T_LOG = 0x91,
};
enum : uint8_t {
  ST_OK = 0, ST_BAD_CRC = 1, ST_BAD_LEN = 2, ST_UNKNOWN = 3,
  ST_BAD_ARGS = 4, ST_DECODE = 5, ST_NO_MEM = 6,
};
enum : uint8_t { MODE_AUTO = 0, MODE_FULL = 1, MODE_PARTIAL = 2, MODE_NONE = 3, REFRESH_GREY = 4 };
static const uint8_t FLAG_PACKBITS = 0x01, FLAG_GREY2 = 0x02;
static const uint32_t MAX_PAYLOAD = 128 * 1024;

// Our framebuffer is a GFXcanvas1: 1 bit per pixel, MSB first, 100 bytes per
// row, bit set = black. That is exactly the wire format, so a DRAW is a row
// copy. The panel wants 1 = white, so every write passes invert=true.
GxEPD2_750_GDEY075T7 epd(PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY);
GFXcanvas1 *canvas = nullptr;
static const uint16_t C_BLACK = 1, C_WHITE = 0;
SPIClass epdSpi(HSPI);

static uint8_t *rxBuf = nullptr;    // payload being received
static uint8_t *pixBuf = nullptr;   // decoded pixels (up to 2bpp full screen)
// Grey screens: 2 bits per pixel, 0 black .. 3 white, MSB first. While one is
// up (greyActive), the canvas holds its threshold (levels 0-1 black) for
// FB_CRC and 1bpp draws are merged into it, so the grey survives overlays.
static uint8_t *greyBuf = nullptr;
static bool greyActive = false;
static uint32_t partialsSinceFull = 0;
static uint32_t fullEvery = 10;     // force a full refresh after N partials
static bool firstDraw = true;
static uint32_t framesDrawn = 0, crcErrors = 0;
// Offline banner: off until the host enables it with CONFIG, so plain CLI use
// never sees it.
static uint32_t offlineAfterS = 0;
static int16_t utcOffsetMin = 0;
static uint32_t lastHostMs = 0;
static bool offlineShown = false;

// ---- CRC32 (IEEE, same as zlib.crc32) -------------------------------------
static uint32_t crcTable[256];
static void crcInit() {
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
    crcTable[i] = c;
  }
}
static uint32_t crcUpdate(uint32_t crc, const uint8_t *p, size_t n) {
  crc = ~crc;
  while (n--) crc = crcTable[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

// ---- Frame output ---------------------------------------------------------
static void sendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint32_t len) {
  uint8_t hdr[8] = {0xA5, 0x5A, type, seq,
                    (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16), (uint8_t)(len >> 24)};
  uint32_t crc = crcUpdate(0, hdr + 2, 6);
  crc = crcUpdate(crc, payload, len);
  uint8_t tail[4] = {(uint8_t)crc, (uint8_t)(crc >> 8), (uint8_t)(crc >> 16), (uint8_t)(crc >> 24)};
  // Pace output in small chunks: the macOS CH340 driver drops bytes from long
  // bursts at 2 Mbaud. Replies are small, so this costs little.
  auto paced = [](const uint8_t *p, size_t n) {
    while (n) {
      size_t k = min<size_t>(n, TX_CHUNK);
      Serial.write(p, k);
      Serial.flush();
      delayMicroseconds(TX_GAP_US);
      p += k; n -= k;
    }
  };
  paced(hdr, 8);
  if (len) paced(payload, len);
  paced(tail, 4);
}
static void sendAck(uint8_t seq, uint8_t status, const char *msg = nullptr) {
  uint8_t buf[96];
  buf[0] = status;
  size_t n = 1;
  if (msg) { size_t m = strnlen(msg, sizeof(buf) - 1); memcpy(buf + 1, msg, m); n += m; }
  sendFrame(T_ACK, seq, buf, n);
}
static void sendText(uint8_t type, uint8_t seq, const String &s) {
  sendFrame(type, seq, (const uint8_t *)s.c_str(), s.length());
}

// ---- Peripherals ----------------------------------------------------------
static bool readSht40(float &t, float &rh) {
  Wire.beginTransmission(ADDR_SHT40);
  Wire.write(0xFD);  // measure, high precision
  if (Wire.endTransmission() != 0) return false;
  delay(10);
  if (Wire.requestFrom((int)ADDR_SHT40, 6) != 6) return false;
  uint8_t d[6];
  for (int i = 0; i < 6; i++) d[i] = Wire.read();
  uint16_t rt = (d[0] << 8) | d[1], rr = (d[3] << 8) | d[4];
  t = -45 + 175.0f * rt / 65535.0f;
  rh = constrain(-6 + 125.0f * rr / 65535.0f, 0.0f, 100.0f);
  return true;
}
static uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }
static bool readRtc(struct tm &tmv, bool &valid) {
  Wire.beginTransmission(ADDR_RTC);
  Wire.write(0x02);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)ADDR_RTC, 7) != 7) return false;
  uint8_t r[7];
  for (int i = 0; i < 7; i++) r[i] = Wire.read();
  valid = !(r[0] & 0x80);  // VL bit: clock integrity lost
  tmv = {};
  tmv.tm_sec = bcd2bin(r[0] & 0x7F);
  tmv.tm_min = bcd2bin(r[1] & 0x7F);
  tmv.tm_hour = bcd2bin(r[2] & 0x3F);
  tmv.tm_mday = bcd2bin(r[3] & 0x3F);
  tmv.tm_wday = r[4] & 0x07;
  tmv.tm_mon = bcd2bin(r[5] & 0x1F) - 1;
  tmv.tm_year = bcd2bin(r[6]) + ((r[5] & 0x80) ? 200 : 100);
  return true;
}
static bool writeRtc(time_t epoch) {
  struct tm tmv;
  gmtime_r(&epoch, &tmv);
  Wire.beginTransmission(ADDR_RTC);
  Wire.write(0x02);
  Wire.write(bin2bcd(tmv.tm_sec));  // clears VL
  Wire.write(bin2bcd(tmv.tm_min));
  Wire.write(bin2bcd(tmv.tm_hour));
  Wire.write(bin2bcd(tmv.tm_mday));
  Wire.write(tmv.tm_wday);
  Wire.write(bin2bcd(tmv.tm_mon + 1) | (tmv.tm_year >= 200 ? 0x80 : 0));
  Wire.write(bin2bcd(tmv.tm_year % 100));
  return Wire.endTransmission() == 0;
}
static uint32_t readBatteryMv() {
  digitalWrite(PIN_BAT_EN, HIGH);
  delay(5);
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
  digitalWrite(PIN_BAT_EN, LOW);
  return (sum / 8) * 2;  // 10k/10k divider
}
static void setLed(bool on) { digitalWrite(PIN_LED, on ? LOW : HIGH); }

// Buzzer: LEDC PWM, stopped from loop() so the command returns immediately.
static const int BUZZER_CH = 0;
static uint32_t buzzUntil = 0;
static void buzz(uint16_t hz, uint16_t ms) {
  ledcWriteTone(BUZZER_CH, hz);
  buzzUntil = millis() + ms;
  if (!buzzUntil) buzzUntil = 1;
}
static void buzzService() {
  if (buzzUntil && (int32_t)(millis() - buzzUntil) >= 0) { ledcWriteTone(BUZZER_CH, 0); buzzUntil = 0; }
}

// ---- Buttons (polled in their own task, so refreshes don't drop presses) --
struct ButtonEvent { uint8_t key; uint8_t kind; uint16_t ms; };  // kind 0=short 1=long
static QueueHandle_t buttonQueue;
static void buttonTask(void *) {
  bool down[3] = {false, false, false};
  uint32_t since[3] = {0, 0, 0};
  for (;;) {
    uint32_t now = millis();
    for (int i = 0; i < 3; i++) {
      bool pressed = digitalRead(PIN_KEYS[i]) == LOW;
      if (pressed && !down[i]) { down[i] = true; since[i] = now; }
      else if (!pressed && down[i]) {
        down[i] = false;
        uint32_t held = now - since[i];
        if (held >= 30) {
          ButtonEvent e{(uint8_t)i, (uint8_t)(held >= 1000 ? 1 : 0), (uint16_t)min<uint32_t>(held, 65535)};
          xQueueSend(buttonQueue, &e, 0);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---- Display --------------------------------------------------------------
static bool packbitsDecode(const uint8_t *src, uint32_t srcLen, uint8_t *dst, uint32_t dstLen) {
  uint32_t i = 0, o = 0;
  while (i < srcLen && o < dstLen) {
    int8_t n = (int8_t)src[i++];
    if (n >= 0) {
      uint32_t cnt = n + 1;
      if (i + cnt > srcLen || o + cnt > dstLen) return false;
      memcpy(dst + o, src + i, cnt); i += cnt; o += cnt;
    } else if (n != -128) {
      uint32_t cnt = 1 - n;
      if (i >= srcLen || o + cnt > dstLen) return false;
      memset(dst + o, src[i++], cnt); o += cnt;
    }
  }
  return o == dstLen;
}

// Copy a 1bpp region (1 = black, MSB first, rows padded to bytes) into the
// canvas. x is a multiple of 8, so rows are byte-aligned; a partial last byte
// is merged so pixels right of the region are kept.
static void blitRegion(int x, int y, int w, int h, const uint8_t *bits) {
  uint8_t *fb = canvas->getBuffer();
  const int stride = (w + 7) / 8, full = w / 8, rem = w % 8;
  const uint8_t mask = rem ? (uint8_t)(0xFF << (8 - rem)) : 0;
  for (int row = 0; row < h; row++) {
    uint8_t *dst = fb + (y + row) * (W / 8) + x / 8;
    const uint8_t *src = bits + row * stride;
    memcpy(dst, src, full);
    if (rem) dst[full] = (dst[full] & ~mask) | (src[full] & mask);
  }
}

// Copy a canvas region (1bpp) into the grey buffer: black -> 0, white -> 3.
static void canvasToGrey(int x, int y, int w, int h) {
  const uint8_t *fb = canvas->getBuffer();
  for (int row = y; row < y + h; row++)
    for (int col = x; col < x + w; col++) {
      bool black = fb[row * (W / 8) + col / 8] & (0x80 >> (col % 8));
      uint8_t *g = greyBuf + row * (W / 4) + col / 4;
      int sh = 6 - 2 * (col % 4);
      *g = (*g & ~(3 << sh)) | ((black ? 0 : 3) << sh);
    }
}
// Canvas = threshold of the grey buffer (levels 0,1 black; 2,3 white).
static void greyToCanvas() {
  uint8_t *fb = canvas->getBuffer();
  for (uint32_t i = 0; i < (uint32_t)W * H / 8; i++) {
    uint8_t a = greyBuf[2 * i], b = greyBuf[2 * i + 1], out = 0;
    for (int k = 0; k < 4; k++) out |= ((a >> (6 - 2 * k)) & 2) ? 0 : (0x80 >> k);
    for (int k = 0; k < 4; k++) out |= ((b >> (6 - 2 * k)) & 2) ? 0 : (0x08 >> k);
    fb[i] = out;
  }
}

// Returns the refresh actually used.
static uint8_t refresh(uint8_t mode, int x, int y, int w, int h) {
  if (mode == MODE_NONE) return MODE_NONE;
  if (greyActive) {  // grey refresh is full-screen only
    epd.writeImage_4G(greyBuf, 2, 0, 0, W, H, false);
    epd.refresh(false);
    epd.powerOff();
    partialsSinceFull = 0;
    firstDraw = false;
    return REFRESH_GREY;
  }
  bool full = mode == MODE_FULL || firstDraw ||
              (mode == MODE_AUTO && partialsSinceFull >= fullEvery);
  const uint8_t *fb = canvas->getBuffer();
  if (full) {  // same sequence as GxEPD2_BW::display(false)
    epd.writeImageForFullRefresh(fb, 0, 0, W, H, true);
    epd.refresh(false);
    epd.writeImageAgain(fb, 0, 0, W, H, true);
    epd.powerOff();
    partialsSinceFull = 0;
    firstDraw = false;
    return MODE_FULL;
  }
  // same sequence as GxEPD2_BW::displayWindow()
  epd.writeImagePart(fb, x, y, W, H, x, y, w, h, true);
  epd.refresh(x, y, w, h);
  epd.writeImagePartAgain(fb, x, y, W, H, x, y, w, h, true);
  partialsSinceFull++;
  return MODE_PARTIAL;
}

static void drawCentered(const char *s, int y, const GFXfont *font) {
  canvas->setFont(font);
  int16_t bx, by; uint16_t bw, bh;
  canvas->getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  canvas->setCursor((W - bw) / 2 - bx, y);
  canvas->print(s);
}
static void drawBootScreen() {
  canvas->fillScreen(C_WHITE);
  canvas->setTextColor(C_BLACK);
  drawCentered("reTerminal USB display", 200, &FreeSansBold18pt7b);
  String line = String("fw ") + FW_VERSION + "  -  waiting for host on USB";
  drawCentered(line.c_str(), 250, &FreeSans12pt7b);
  drawCentered(WiFi.macAddress().c_str(), 290, &FreeSans12pt7b);
  refresh(MODE_FULL, 0, 0, W, H);
}

static bool readSht40(float &t, float &rh);
static bool readRtc(struct tm &tmv, bool &valid);
static void drawOfflineBanner() {
  const int BY = H - 40;
  char text[96] = "USB host offline";
  struct tm tmv; bool valid = false;
  if (readRtc(tmv, valid) && valid) {
    // The banner is drawn offline_after_s after the host went quiet: back-date it.
    long secs = tmv.tm_hour * 3600L + tmv.tm_min * 60L + tmv.tm_sec + utcOffsetMin * 60L -
                (long)((millis() - lastHostMs) / 1000);
    long mins = (((secs >= 0 ? secs : secs - 59) / 60) % 1440 + 1440) % 1440;  // floor
    snprintf(text, sizeof(text), "USB host offline since %02ld:%02ld", mins / 60, mins % 60);
  }
  float tc, rh;
  if (readSht40(tc, rh)) {
    size_t n = strlen(text);
    snprintf(text + n, sizeof(text) - n, "   %.1f C  %.0f%%", tc, rh);
  }
  canvas->fillRect(0, BY, W, 40, C_BLACK);
  canvas->setTextColor(C_WHITE);
  canvas->setFont(&FreeSans12pt7b);
  canvas->setCursor(16, BY + 28);
  canvas->print(text);
  canvas->setTextColor(C_BLACK);
  if (greyActive) canvasToGrey(0, BY, W, 40);
  refresh(MODE_PARTIAL, 0, BY, W, 40);
}

// ---- Command handlers -----------------------------------------------------
static inline uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static inline uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

static String infoJson() {
  String s = "{\"fw\":\"" FW_VERSION "\",\"proto\":";
  s += PROTO_VERSION;
  s += ",\"model\":\"reterminal_e1001\",\"mac\":\"" + WiFi.macAddress() + "\"";
  s += ",\"width\":" + String(W) + ",\"height\":" + String(H) + ",\"bpp\":1,\"grey_levels\":4";
  s += ",\"max_payload\":" + String(MAX_PAYLOAD) + "}";
  return s;
}
static String statusJson() {
  float t = NAN, rh = NAN;
  bool sht = readSht40(t, rh);
  struct tm tmv; bool rtcValid = false;
  bool rtc = readRtc(tmv, rtcValid);
  char ts[32] = "";
  if (rtc) strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &tmv);
  String s = "{\"uptime_ms\":" + String(millis());
  s += ",\"temp_c\":" + (sht ? String(t, 2) : String("null"));
  s += ",\"humidity\":" + (sht ? String(rh, 1) : String("null"));
  s += ",\"battery_mv\":" + String(readBatteryMv());
  s += ",\"rtc\":" + (rtc ? "\"" + String(ts) + "\"" : String("null"));
  s += ",\"rtc_valid\":" + String(rtc && rtcValid ? "true" : "false");
  s += ",\"frames_drawn\":" + String(framesDrawn);
  s += ",\"crc_errors\":" + String(crcErrors);
  s += ",\"partials_since_full\":" + String(partialsSinceFull);
  s += ",\"full_every\":" + String(fullEvery);
  s += ",\"grey_active\":" + String(greyActive ? "true" : "false");
  s += ",\"offline_after_s\":" + String(offlineAfterS);
  s += ",\"offline_shown\":" + String(offlineShown ? "true" : "false");
  s += ",\"utc_offset_min\":" + String(utcOffsetMin);
  s += ",\"free_heap\":" + String(ESP.getFreeHeap());
  s += ",\"free_psram\":" + String(ESP.getFreePsram()) + "}";
  return s;
}

static void handleDraw(uint8_t seq, const uint8_t *p, uint32_t len) {
  if (len < 10) return sendAck(seq, ST_BAD_LEN);
  int x = rd16(p), y = rd16(p + 2), w = rd16(p + 4), h = rd16(p + 6);
  uint8_t mode = p[8], flags = p[9];
  bool grey = flags & FLAG_GREY2;
  bool fullScreen = x == 0 && y == 0 && w == W && h == H;
  if (w == 0 || h == 0 || x + w > W || y + h > H || (x % 8) != 0)
    return sendAck(seq, ST_BAD_ARGS, "region out of bounds or x not multiple of 8");
  if (grey && !fullScreen) return sendAck(seq, ST_BAD_ARGS, "grey draws must be full screen");
  uint32_t need = grey ? (uint32_t)W * H / 4 : (uint32_t)((w + 7) / 8) * h;
  const uint8_t *data = p + 10;
  uint32_t dataLen = len - 10;
  const uint8_t *bits;
  if (flags & FLAG_PACKBITS) {
    if (!packbitsDecode(data, dataLen, pixBuf, need)) return sendAck(seq, ST_DECODE, "packbits");
    bits = pixBuf;
  } else {
    if (dataLen != need) return sendAck(seq, ST_BAD_LEN, "pixel data size");
    bits = data;
  }
  uint32_t t0 = millis();
  if (grey) {
    memcpy(greyBuf, bits, need);
    greyActive = true;
    greyToCanvas();
  } else {
    blitRegion(x, y, w, h, bits);
    if (greyActive) {
      if (fullScreen) {  // a whole 1bpp screen ends grey mode; the driver
        greyActive = false;  // then needs a full refresh, so report one
        firstDraw = true;
      }
      else canvasToGrey(x, y, w, h);
    }
  }
  uint32_t t1 = millis();
  uint8_t used = refresh(mode, x, y, w, h);
  uint32_t t2 = millis();
  framesDrawn++;
  char msg[80];
  snprintf(msg, sizeof(msg), "{\"refresh\":%u,\"ms\":%lu,\"blit_ms\":%lu,\"refresh_ms\":%lu}", used,
           (unsigned long)(t2 - t0), (unsigned long)(t1 - t0), (unsigned long)(t2 - t1));
  sendAck(seq, ST_OK, msg);
}

static void handleFrame(uint8_t type, uint8_t seq, const uint8_t *p, uint32_t len) {
  switch (type) {
    case T_PING: sendFrame(T_ACK, seq, (const uint8_t *)"\0", 1); break;
    case T_INFO: sendText(T_INFO_R, seq, infoJson()); break;
    case T_STATUS: sendText(T_STATUS_R, seq, statusJson()); break;
    case T_FB_CRC: {  // CRC32 of the 1bpp framebuffer (1 = black), or with p[0]=1 the grey one
      uint32_t c = (len >= 1 && p[0] == 1) ? crcUpdate(0, greyBuf, W * H / 4)
                                            : crcUpdate(0, canvas->getBuffer(), W * H / 8);
      uint8_t r[5] = {ST_OK, (uint8_t)c, (uint8_t)(c >> 8), (uint8_t)(c >> 16), (uint8_t)(c >> 24)};
      sendFrame(T_ACK, seq, r, 5);
      break;
    }
    case T_DRAW: handleDraw(seq, p, len); break;
    case T_REFRESH: {
      uint8_t mode = len >= 1 ? p[0] : MODE_FULL;
      uint8_t used = refresh(mode == MODE_NONE ? MODE_FULL : mode, 0, 0, W, H);
      char msg[24]; snprintf(msg, sizeof(msg), "{\"refresh\":%u}", used);
      sendAck(seq, ST_OK, msg);
      break;
    }
    case T_CLEAR:
      greyActive = false;
      canvas->fillScreen(C_WHITE);
      refresh(MODE_FULL, 0, 0, W, H);
      sendAck(seq, ST_OK);
      break;
    case T_LED:
      if (len < 1) return sendAck(seq, ST_BAD_LEN);
      setLed(p[0]); sendAck(seq, ST_OK); break;
    case T_BUZZ:
      if (len < 4) return sendAck(seq, ST_BAD_LEN);
      buzz(rd16(p), min<uint16_t>(rd16(p + 2), 5000));
      sendAck(seq, ST_OK); break;
    case T_SET_TIME:
      if (len < 4) return sendAck(seq, ST_BAD_LEN);
      sendAck(seq, writeRtc((time_t)rd32(p)) ? ST_OK : ST_BAD_ARGS); break;
    case T_CONFIG:
      if (len < 2) return sendAck(seq, ST_BAD_LEN);
      fullEvery = max<uint16_t>(rd16(p), 1);
      if (len >= 4) offlineAfterS = rd16(p + 2);
      if (len >= 6) utcOffsetMin = (int16_t)rd16(p + 4);
      sendAck(seq, ST_OK); break;
    default: sendAck(seq, ST_UNKNOWN);
  }
}

// ---- Frame parser ---------------------------------------------------------
enum ParseState { S_SYNC1, S_SYNC2, S_HDR, S_PAYLOAD, S_CRC };
static ParseState state = S_SYNC1;
static uint8_t hdr[6], crcBytes[4];
static uint32_t pos = 0, plen = 0;
static uint32_t lastByteMs = 0;

static void parseByte(uint8_t b) {
  switch (state) {
    case S_SYNC1: if (b == 0xA5) state = S_SYNC2; break;
    case S_SYNC2: state = (b == 0x5A) ? S_HDR : (b == 0xA5 ? S_SYNC2 : S_SYNC1); pos = 0; break;
    case S_HDR:
      hdr[pos++] = b;
      if (pos == 6) {
        plen = rd32(hdr + 2);
        pos = 0;
        if (plen > MAX_PAYLOAD) { sendAck(hdr[1], ST_BAD_LEN, "payload too large"); state = S_SYNC1; }
        else state = plen ? S_PAYLOAD : S_CRC;
      }
      break;
    case S_PAYLOAD:
      rxBuf[pos++] = b;
      if (pos == plen) { pos = 0; state = S_CRC; }
      break;
    case S_CRC:
      crcBytes[pos++] = b;
      if (pos == 4) {
        uint32_t want = rd32(crcBytes);
        uint32_t got = crcUpdate(crcUpdate(0, hdr, 6), rxBuf, plen);
        state = S_SYNC1;
        if (want != got) { crcErrors++; sendAck(hdr[1], ST_BAD_CRC); }
        else {
          lastHostMs = millis();
          if (offlineShown) { offlineShown = false; sendFrame(T_ONLINE, 0, nullptr, 0); }
          handleFrame(hdr[0], hdr[1], rxBuf, plen);
        }
      }
      break;
  }
}

// ---- Setup / loop ---------------------------------------------------------
void setup() {
  Serial.setRxBufferSize(65536);
  Serial.begin(LINK_BAUD);
  crcInit();

  pinMode(PIN_LED, OUTPUT); setLed(false);
  ledcSetup(BUZZER_CH, 2700, 10);
  ledcAttachPin(PIN_BUZZER, BUZZER_CH);
  ledcWriteTone(BUZZER_CH, 0);
  pinMode(PIN_BAT_EN, OUTPUT); digitalWrite(PIN_BAT_EN, LOW);
  for (int k : PIN_KEYS) pinMode(k, INPUT_PULLUP);
  analogReadResolution(12);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);

  rxBuf = (uint8_t *)ps_malloc(MAX_PAYLOAD);
  pixBuf = (uint8_t *)ps_malloc(W * H / 4);
  greyBuf = (uint8_t *)ps_malloc(W * H / 4);

  epdSpi.begin(PIN_EPD_SCK, -1, PIN_EPD_MOSI, -1);
  epd.selectSPI(epdSpi, SPISettings(4000000, MSBFIRST, SPI_MODE0));
  epd.init(0);  // 0 = no diagnostics on Serial (it carries the protocol)
  // GFXcanvas1 mallocs its 48 KB buffer; with PSRAM enabled, allocations
  // this large land in PSRAM.
  canvas = new GFXcanvas1(W, H);
  if (!canvas || !canvas->getBuffer() || !rxBuf || !pixBuf || !greyBuf) {
    // Cannot work without a framebuffer: say so on the wire and blink.
    for (bool on = true;; on = !on) {
      setLed(on);
      sendText(T_LOG, 0, "fatal: framebuffer allocation failed");
      delay(1000);
    }
  }

  buttonQueue = xQueueCreate(16, sizeof(ButtonEvent));
  xTaskCreatePinnedToCore(buttonTask, "buttons", 2048, nullptr, 2, nullptr, 0);

  drawBootScreen();
  sendText(T_HELLO, 0, infoJson());
}

void loop() {
  // Bulk reads: one HAL call per byte is too slow to keep up with 2 Mbaud.
  static uint8_t chunk[4096];
  int avail;
  while ((avail = Serial.available()) > 0) {
    size_t n = Serial.read(chunk, min<size_t>(avail, sizeof(chunk)));
    size_t i = 0;
    while (i < n) {
      if (state == S_PAYLOAD) {  // fast path: copy payload bytes in one go
        size_t take = min<size_t>(n - i, plen - pos);
        memcpy(rxBuf + pos, chunk + i, take);
        pos += take; i += take;
        if (pos == plen) { pos = 0; state = S_CRC; }
      } else {
        parseByte(chunk[i++]);
      }
    }
    lastByteMs = millis();
  }
  // Drop a half-received frame if the host goes quiet mid-frame.
  if (state != S_SYNC1 && millis() - lastByteMs > 1000) state = S_SYNC1;

  if (offlineAfterS && !offlineShown && millis() - lastHostMs > offlineAfterS * 1000UL) {
    drawOfflineBanner();
    offlineShown = true;
  }

  buzzService();
  ButtonEvent e;
  while (xQueueReceive(buttonQueue, &e, 0) == pdTRUE) {
    uint8_t p[4] = {e.key, e.kind, (uint8_t)e.ms, (uint8_t)(e.ms >> 8)};
    sendFrame(T_EVENT_BUTTON, 0, p, 4);
  }
  delay(1);
}
