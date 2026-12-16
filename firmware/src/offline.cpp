// Offline mode: what the device does on its own once the host has been quiet
// for offline_after_s.
//
//   wifi   fetch screens from a TRMNL/BYOS server (same identity as the host bridge)
//   sd     slideshow of /slides/*.png|bmp on the microSD card
//   clock  a banner along the bottom: when the host went away, the time, sensors
//
// "auto" picks the first that is configured. Between steps the device either
// stays awake (USB power, or sleep = never) or deep-sleeps with the panel
// unpowered and wakes on a timer or any button. State that must survive deep
// sleep lives in RTC memory; the base frame lives in flash (display.cpp).
#include "app.h"
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <PNGdec.h>
#include <SD.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <Fonts/FreeSans12pt7b.h>
#include <vector>
#include <algorithm>

static const int BANNER_H = 40, BANNER_Y = H - BANNER_H;
static const uint32_t OST_MAGIC = 0x52544F35;  // "RTO5"
static const char *TRMNL_FW = "1.6.10", *TRMNL_MODEL = "reterminal_e1001";

struct OfflineState {
  uint32_t magic;
  bool active;
  uint8_t source;          // SRC_CLOCK / SRC_SD / SRC_WIFI in use
  bool bannerOnPanel;
  uint32_t since;          // UTC epoch the host went quiet, 0 if unknown
  uint16_t bannerPartials;
  int16_t slide;
  uint32_t lastLogEpoch;
  uint32_t rateS;          // TRMNL refresh rate
  char banner[128];        // banner text on the panel ("left|right")
  char lastFile[96];       // last TRMNL filename drawn
  char lastError[64];
};
RTC_DATA_ATTR static OfflineState ost;
static uint32_t nextStepMs = 0;  // awake mode: when to step next (0 = on buttons only)
static uint32_t ignoreButtonsUntil = 0;  // the press that woke us is also seen by the button task

void deviceDrew();  // main.cpp: our own content is on the panel

bool offlineActive() { return ost.magic == OST_MAGIC && ost.active; }

const char *offlineSourceName() {
  static const char *const n[] = {"auto", "clock", "sd", "wifi"};
  return offlineActive() ? n[ost.source & 3] : "";
}

static void setError(const char *msg) {
  strlcpy(ost.lastError, msg, sizeof(ost.lastError));
  if (msg[0]) sendLog("offline: %s", msg);
}

// ---- Time -------------------------------------------------------------------
static bool localTm(time_t utc, struct tm &out) {
  if (!utc) return false;
  time_t t = utc + cfg.utcOffsetMin * 60L;
  gmtime_r(&t, &out);
  return true;
}

// Seconds to the next multiple of `period` minutes (local time), at least 5.
static uint32_t secondsToNext(uint32_t periodMin) {
  time_t now;
  if (!rtcEpoch(now)) return periodMin * 60;
  struct tm t;
  localTm(now, t);
  uint32_t into = (t.tm_min % periodMin) * 60 + t.tm_sec;
  uint32_t s = periodMin * 60 - into;
  return s < 5 ? s + periodMin * 60 : s + 1;  // +1: land just after the minute turns
}

// ---- Banner -----------------------------------------------------------------
static void composeBanner(char *out, size_t n) {
  char left[64] = "Host offline", right[64] = "";
  struct tm t;
  if (localTm(ost.since, t)) snprintf(left, sizeof(left), "Host offline since %02d:%02d", t.tm_hour, t.tm_min);
  if (ost.lastError[0] && ost.source != SRC_CLOCK) strlcat(left, " (fallback)", sizeof(left));
  time_t now;
  size_t r = 0;
  if (cfg.clock && rtcEpoch(now) && localTm(now, t)) r += snprintf(right + r, sizeof(right) - r, "%02d:%02d   ", t.tm_hour, t.tm_min);
  float tc, rh;
  if (tempCached(tc, rh)) r += snprintf(right + r, sizeof(right) - r, "%.1f C  %.0f%%   ", tc, rh);
  if (!usbPowered()) snprintf(right + r, sizeof(right) - r, "bat %d%%", batteryPct(readBatteryMv()));
  snprintf(out, n, "%s|%s", left, right);
}

static void renderBanner(const char *text) {
  char left[128];
  strlcpy(left, text, sizeof(left));
  char *right = strchr(left, '|');
  if (right) *right++ = 0;
  canvas->fillRect(0, BANNER_Y, W, BANNER_H, C_BLACK);
  canvas->setTextColor(C_WHITE);
  canvas->setFont(&FreeSans12pt7b);
  canvas->setCursor(16, BANNER_Y + 28);
  canvas->print(left);
  if (right && *right) {
    int16_t bx, by;
    uint16_t bw, bh;
    canvas->getTextBounds(right, 0, 0, &bx, &by, &bw, &bh);
    canvas->setCursor(W - 16 - bw - bx, BANNER_Y + 28);
    canvas->print(right);
  }
  canvas->setTextColor(C_BLACK);
  if (greyActive) canvasToGrey(0, BANNER_Y, W, BANNER_H);
}

static void bannerStep() {
  char text[128];
  composeBanner(text, sizeof(text));
  if (ost.bannerOnPanel && strcmp(text, ost.banner) == 0) return;
  bool full = ost.bannerPartials >= cfg.clockFullEvery;
  renderBanner(text);
  uint8_t used = refreshBanner(BANNER_Y, BANNER_H, full);
  ost.bannerPartials = used == MODE_PARTIAL ? ost.bannerPartials + 1 : 0;
  strlcpy(ost.banner, text, sizeof(ost.banner));
  ost.bannerOnPanel = true;
  deviceDrew();
}

// ---- Image decoding (PNG, 1-bit BMP) into the framebuffers -----------------
// Decodes to 2bpp levels in pixBuf, centred and cropped, white around it.
// A picture with only black and white goes out as 1bpp (partials allowed),
// otherwise as 4-level grey.
struct DecodeCtx { int ox, oy; bool mid; uint16_t *line; };
static PNG *png = nullptr;

static inline void putLevel(int x, int y, uint8_t lv, DecodeCtx &c) {
  x += c.ox; y += c.oy;
  if (x < 0 || y < 0 || x >= W || y >= H) return;
  if (lv == 1 || lv == 2) c.mid = true;
  uint8_t *g = pixBuf + y * (W / 4) + x / 4;
  int sh = 6 - 2 * (x % 4);
  *g = (*g & ~(3 << sh)) | (lv << sh);
}

static int pngLine(PNGDRAW *d) {
  DecodeCtx &c = *(DecodeCtx *)d->pUser;
  png->getLineAsRGB565(d, c.line, PNG_RGB565_LITTLE_ENDIAN, 0xFFFFFFFF);
  for (int x = 0; x < d->iWidth; x++) {
    uint16_t p = c.line[x];
    uint32_t r = (p >> 11) * 255 / 31, g = ((p >> 5) & 63) * 255 / 63, b = (p & 31) * 255 / 31;
    uint32_t lum = (r * 299 + g * 587 + b * 114) / 1000;
    putLevel(x, d->y, (lum + 42) / 85, c);
  }
  esp_task_wdt_reset();
  return 1;
}

static bool decodePng(const uint8_t *data, size_t len, DecodeCtx &c, String &err) {
  if (!png) png = new (ps_malloc(sizeof(PNG))) PNG();
  if (!png || png->openRAM((uint8_t *)data, len, pngLine) != PNG_SUCCESS) { err = "bad png"; return false; }
  int w = png->getWidth(), h = png->getHeight();
  c.ox = (W - w) / 2; c.oy = (H - h) / 2;
  c.line = (uint16_t *)ps_malloc(w * 2);
  bool ok = c.line && png->decode(&c, 0) == PNG_SUCCESS;
  png->close();
  free(c.line);
  if (!ok) err = "png decode failed";
  return ok;
}

static bool decodeBmp(const uint8_t *d, size_t len, DecodeCtx &c, String &err) {
  auto u16 = [&](size_t o) { return (uint32_t)d[o] | (d[o + 1] << 8); };
  auto u32 = [&](size_t o) { return u16(o) | (u16(o + 2) << 16); };
  if (len < 62 || d[0] != 'B' || d[1] != 'M') { err = "bad bmp"; return false; }
  uint32_t off = u32(10), hdr = u32(14);
  int32_t w = (int32_t)u32(18), h = (int32_t)u32(22);
  if (u16(28) != 1 || u32(30) != 0) { err = "only uncompressed 1-bit bmp"; return false; }
  bool topDown = h < 0;
  if (topDown) h = -h;
  // Palette entry 0 decides what a 0 bit means.
  const uint8_t *pal = d + 14 + hdr;
  bool zeroIsBlack = (pal[0] + pal[1] + pal[2]) < 384;
  uint32_t stride = ((w + 31) / 32) * 4;
  if (off + stride * h > len) { err = "truncated bmp"; return false; }
  c.ox = (W - w) / 2; c.oy = (H - h) / 2;
  for (int y = 0; y < h; y++) {
    const uint8_t *row = d + off + stride * (topDown ? y : h - 1 - y);
    for (int x = 0; x < w; x++) {
      bool bit = row[x / 8] & (0x80 >> (x % 8));
      putLevel(x, y, (bit != zeroIsBlack) ? 3 : 0, c);
    }
  }
  return true;
}

// Decode and show a full-screen picture. Returns false (screen untouched) on error.
static bool showPicture(const uint8_t *data, size_t len, String &err) {
  DecodeCtx c{0, 0, false, nullptr};
  memset(pixBuf, 0xFF, GREY_BYTES);  // white
  bool ok = len > 8 && data[0] == 0x89 && data[1] == 'P' ? decodePng(data, len, c, err)
            : len > 2 && data[0] == 'B' && data[1] == 'M' ? decodeBmp(data, len, c, err)
                                                          : (err = "not a png or bmp", false);
  if (!ok) return false;
  if (c.mid) {
    memcpy(greyBuf, pixBuf, GREY_BYTES);
    greyActive = true;
    greyToCanvas();
  } else {
    if (greyActive) { greyActive = false; firstDraw = true; }  // leaving grey needs a full refresh
    memcpy(greyBuf, pixBuf, GREY_BYTES);
    greyToCanvas();
  }
  refresh(MODE_AUTO, 0, 0, W, H);
  ost.bannerOnPanel = false;
  deviceDrew();
  saveFrame();  // the base for deep-sleep wakes
  return true;
}

// ---- Wi-Fi / TRMNL ----------------------------------------------------------
class BufStream : public Stream {
 public:
  uint8_t *buf; size_t cap, len = 0; bool overflow = false;
  BufStream(uint8_t *b, size_t c) : buf(b), cap(c) {}
  size_t write(uint8_t ch) override { return write(&ch, 1); }
  size_t write(const uint8_t *p, size_t n) override {
    if (len + n > cap) { overflow = true; return 0; }
    memcpy(buf + len, p, n);
    len += n;
    esp_task_wdt_reset();
    return n;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
};

static bool wifiUp() {
  if (WiFi.status() == WL_CONNECTED) return true;
  setCpuFrequencyMhz(240);  // connect and fetch quickly; wifiDown restores cpu_mhz
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("reterminal-e1001");
  WiFi.begin(cfg.wifiSsid.c_str(), cfg.wifiPass.c_str());
  for (uint32_t t0 = millis(); millis() - t0 < 15000;) {
    if (WiFi.status() == WL_CONNECTED) return true;
    esp_task_wdt_reset();
    delay(100);
  }
  return false;
}
static void wifiDown() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  applyCpuClock();
}

// .local names need mDNS; plain DNS cannot resolve them.
static bool resolveHost(const String &host, IPAddress &ip) {
  if (ip.fromString(host)) return true;
  if (host.endsWith(".local")) {
    static bool mdns = false;
    if (!mdns) mdns = MDNS.begin("reterminal-e1001");
    ip = MDNS.queryHost(host.substring(0, host.length() - 6), 3000);
    return ip != IPAddress();
  }
  return WiFi.hostByName(host.c_str(), ip) == 1;
}

// GET an http:// URL into buf. Returns the HTTP status, or < 0 on error.
static int httpGet(const String &url, uint8_t *buf, size_t cap, size_t &len, bool withAuth) {
  if (!url.startsWith("http://")) return -100;
  String rest = url.substring(7);
  int slash = rest.indexOf('/');
  String hostPort = slash < 0 ? rest : rest.substring(0, slash), path = slash < 0 ? "/" : rest.substring(slash);
  int colon = hostPort.lastIndexOf(':');
  String host = colon > 0 ? hostPort.substring(0, colon) : hostPort;
  uint16_t port = colon > 0 ? hostPort.substring(colon + 1).toInt() : 80;
  IPAddress ip;
  if (!resolveHost(host, ip)) return -101;
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(15000);
  if (!http.begin(client, ip.toString(), port, path)) return -102;
  char batt[8], rssi[8], rate[8];
  snprintf(batt, sizeof(batt), "%.2f", readBatteryMv() / 1000.0);
  snprintf(rssi, sizeof(rssi), "%d", WiFi.RSSI());
  snprintf(rate, sizeof(rate), "%lu", (unsigned long)(ost.rateS ? ost.rateS : 900));
  http.addHeader("ID", WiFi.macAddress());
  if (withAuth) {
    http.addHeader("Access-Token", cfg.trmnlKey);
    http.addHeader("Refresh-Rate", rate);
    http.addHeader("Battery-Voltage", batt);
    http.addHeader("FW-Version", TRMNL_FW);
    http.addHeader("Model", TRMNL_MODEL);
    http.addHeader("RSSI", rssi);
    http.addHeader("Width", String(W));
    http.addHeader("Height", String(H));
    http.addHeader("USB-Connected", usbPowered() ? "true" : "false");
    http.addHeader("Update-Source", "device-wifi");
  } else {
    http.addHeader("Access-Token", cfg.trmnlKey);
  }
  int code = http.GET();
  if (code > 0) {
    BufStream s(buf, cap);
    int n = http.writeToStream(&s);
    len = s.len;
    if (n < 0 || s.overflow) code = -103;
  }
  http.end();
  return code;
}

// One /api/display round. Returns seconds until the next one, or 0 on failure.
static uint32_t trmnlStep() {
  if (!wifiUp()) { setError("wifi connect failed"); wifiDown(); return 0; }
  const size_t CAP = 512 * 1024;
  uint8_t *buf = (uint8_t *)ps_malloc(CAP);
  if (!buf) { setError("no memory"); return 0; }
  size_t len = 0;
  uint32_t next = 0;
  int code = httpGet(cfg.trmnlUrl + "/api/display", buf, 8192, len, true);
  JsonDocument doc;
  if (code == 200 && !deserializeJson(doc, buf, len)) {
    int status = doc["status"] | 0;
    uint32_t rate = constrain((uint32_t)(doc["refresh_rate"] | 900), 30u, 86400u);
    const char *imageUrl = doc["image_url"] | "";
    const char *filename = doc["filename"] | imageUrl;
    if (status == 202) { setError("not registered on server"); next = 300; }
    else if (status != 0 && status != 200) { setError("server status error"); }
    else {
      ost.rateS = rate;
      next = rate;
      setError("");
      if (imageUrl[0] && strcmp(filename, ost.lastFile) != 0) {
        String err;
        int ic = httpGet(imageUrl, buf, CAP, len, false);
        if (ic != 200) { setError("image download failed"); next = 0; }
        else if (!showPicture(buf, len, err)) { setError(err.c_str()); next = 0; }
        else strlcpy(ost.lastFile, filename, sizeof(ost.lastFile));
      }
    }
  } else {
    char e[48];
    snprintf(e, sizeof(e), "display request failed (%d)", code);
    setError(e);
  }
  free(buf);
  wifiDown();
  return next;
}

// ---- microSD ----------------------------------------------------------------
static bool sdMounted = false;

bool sdCardPresent() {
  pinMode(PIN_SD_DET, INPUT);  // 1M external pull-up; the slot switch pulls it low
  return digitalRead(PIN_SD_DET) == LOW;
}
static bool sdBegin() {
  if (sdMounted) return true;
  if (!sdCardPresent()) return false;
  pinMode(PIN_SD_PWR, OUTPUT);
  digitalWrite(PIN_SD_PWR, HIGH);
  delay(20);
  sdMounted = SD.begin(PIN_SD_CS, sharedSpi(), 20000000);
  if (!sdMounted) digitalWrite(PIN_SD_PWR, LOW);
  return sdMounted;
}
static void sdEnd() {
  if (sdMounted) SD.end();
  sdMounted = false;
  pinMode(PIN_SD_CS, INPUT);  // don't back-power the unpowered card
  digitalWrite(PIN_SD_PWR, LOW);
}

static std::vector<String> listSlides() {
  std::vector<String> out;
  File dir = SD.open("/slides");
  if (!dir || !dir.isDirectory()) return out;
  for (File f = dir.openNextFile(); f && out.size() < 500; f = dir.openNextFile()) {
    String n = f.name();
    String lower = n;
    lower.toLowerCase();
    if (!f.isDirectory() && !n.startsWith(".") && (lower.endsWith(".png") || lower.endsWith(".bmp")))
      out.push_back(String("/slides/") + n);
    f.close();
  }
  std::sort(out.begin(), out.end(), [](const String &a, const String &b) { return a < b; });
  return out;
}

static bool sdHasSlides() {
  bool ok = sdBegin() && !listSlides().empty();
  sdEnd();
  return ok;
}

static bool slideStep() {
  if (!sdBegin()) { setError("no sd card"); return false; }
  std::vector<String> slides = listSlides();
  bool ok = false;
  if (slides.empty()) setError("no images in /slides");
  else {
    int n = slides.size();
    ost.slide = ((ost.slide % n) + n) % n;
    File f = SD.open(slides[ost.slide]);
    size_t len = f ? f.size() : 0;
    uint8_t *buf = len && len <= 1024 * 1024 ? (uint8_t *)ps_malloc(len) : nullptr;
    String err;
    if (!buf) setError("slide too large or unreadable");
    else if (f.read(buf, len) != len) setError("slide read failed");
    else if (!showPicture(buf, len, err)) setError(err.c_str());
    else { ok = true; setError(""); }
    free(buf);
    if (f) f.close();
  }
  sdEnd();
  return ok;
}

static void sdLog(time_t now) {
  if (!sdBegin()) return;
  bool fresh = !SD.exists("/log.csv");
  File f = SD.open("/log.csv", FILE_APPEND);
  if (f) {
    if (fresh) f.println("utc,temp_c,humidity,battery_mv,usb_power,offline");
    struct tm t;
    gmtime_r(&now, &t);
    float tc = NAN, rh = NAN;
    tempCached(tc, rh);
    f.printf("%04d-%02d-%02dT%02d:%02d:%02dZ,%.2f,%.1f,%lu,%d,%d\n", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
             t.tm_hour, t.tm_min, t.tm_sec, tc, rh, (unsigned long)readBatteryMv(), usbPowered(), offlineActive());
    f.close();
  }
  sdEnd();
  ost.lastLogEpoch = now;
}

void sdLogService() {
  static uint32_t lastCheck = 0;
  if (!cfg.sdLogS || millis() - lastCheck < 1000) return;
  lastCheck = millis();
  time_t now;
  if (!rtcEpoch(now) || (uint32_t)now - ost.lastLogEpoch < cfg.sdLogS || !sdCardPresent()) return;
  sdLog(now);
}

// ---- Steps and sleep --------------------------------------------------------
static uint8_t chooseSource() {
  bool wifi = cfg.wifiSsid.length() && cfg.trmnlUrl.length() && cfg.trmnlKey.length();
  switch (cfg.offlineSource) {
    case SRC_CLOCK: return SRC_CLOCK;
    case SRC_WIFI: return wifi ? SRC_WIFI : SRC_CLOCK;
    case SRC_SD: return sdHasSlides() ? SRC_SD : SRC_CLOCK;
    default: return wifi ? SRC_WIFI : sdHasSlides() ? SRC_SD : SRC_CLOCK;
  }
}

static bool shouldSleep() {
  if (cfg.sleep == SLEEP_NEVER) return false;
  if (cfg.sleep == SLEEP_ALWAYS) return true;
  return !usbPowered();
}

[[noreturn]] static void goSleep(uint32_t seconds) {
  // A key still held would wake us at once: wait for release (bounded).
  for (uint32_t t0 = millis(); millis() - t0 < 3000;) {
    if (digitalRead(PIN_KEY_GREEN) && digitalRead(PIN_KEY_MIDDLE) && digitalRead(PIN_KEY_LEFT)) break;
    delay(10);
  }
  wifiDown();
  panelSleep();
  hwPrepareSleep();
  Serial.flush();
  esp_sleep_enable_ext1_wakeup((1ULL << PIN_KEY_GREEN) | (1ULL << PIN_KEY_MIDDLE) | (1ULL << PIN_KEY_LEFT),
                               ESP_EXT1_WAKEUP_ANY_LOW);
  if (seconds) esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
  esp_deep_sleep_start();
}

static void step() {
  uint32_t next = 0;
  if (ost.source == SRC_WIFI) next = trmnlStep();
  else if (ost.source == SRC_SD) next = slideStep() ? cfg.slideS : 0;
  if (ost.source == SRC_CLOCK || next == 0) {
    // The clock, or the fallback when Wi-Fi or the card failed (retry in 5 min).
    bannerStep();
    uint32_t clockNext = cfg.clock ? secondsToNext(greyActive ? 15 : 1) : 0;
    next = ost.source == SRC_CLOCK ? clockNext : (clockNext ? min<uint32_t>(clockNext, 300) : 300);
  }
  time_t now;
  if (cfg.sdLogS && rtcEpoch(now) && (uint32_t)now - ost.lastLogEpoch >= cfg.sdLogS && sdCardPresent()) sdLog(now);
  if (shouldSleep()) goSleep(next);
  nextStepMs = next ? millis() + next * 1000 : 0;
  if (next && !nextStepMs) nextStepMs = 1;  // millis() wrapped to 0
}

static void onButton(uint8_t key) {
  if (ost.source == SRC_SD) ost.slide += key == KEY_LEFT ? -1 : 1;
  if (ost.source == SRC_WIFI) ost.lastFile[0] = 0;  // show whatever comes, even the same file
  step();
}

void offlineEnter() {
  ost = {};
  ost.magic = OST_MAGIC;
  ost.active = true;
  time_t now;
  if (rtcEpoch(now)) ost.since = now - (millis() - lastHostMs) / 1000;
  ost.source = chooseSource();
  step();
}

void offlineExit() {
  if (!offlineActive()) return;
  ost.active = false;
  nextStepMs = 0;
  wifiDown();
}

void offlineService() {
  ButtonEvent e;
  while (buttonPoll(e))
    if ((int32_t)(millis() - ignoreButtonsUntil) >= 0 && offlineActive() && (e.kind == BTN_SHORT || e.kind == BTN_LONG || e.kind == BTN_DOUBLE)) onButton(e.key);
  if (offlineActive() && nextStepMs && (int32_t)(millis() - nextStepMs) >= 0) step();
}

// After deep sleep: rebuild what the panel shows, give a host a moment to
// claim us, then do this cycle's step (which normally sleeps again).
bool offlineWakeCycle() {
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (!offlineActive() || (cause != ESP_SLEEP_WAKEUP_TIMER && cause != ESP_SLEEP_WAKEUP_EXT1)) return false;
  if (loadFrame()) {
    if (ost.bannerOnPanel && ost.banner[0]) renderBanner(ost.banner);
    panelAssumeCanvas();
  }
  if (usbPowered()) {
    for (uint32_t t0 = millis(); millis() - t0 < 1500 && offlineActive();) {
      linkPoll();
      delay(5);
    }
    if (!offlineActive()) return true;  // a host spoke: back to normal operation
  }
  if (cause == ESP_SLEEP_WAKEUP_EXT1) {
    uint64_t m = esp_sleep_get_ext1_wakeup_status();
    ignoreButtonsUntil = millis() + 1500;
    onButton(m & (1ULL << PIN_KEY_LEFT) ? KEY_LEFT : m & (1ULL << PIN_KEY_MIDDLE) ? KEY_MIDDLE : KEY_GREEN);
  } else {
    step();
  }
  return true;
}

void offlineStatus(String &s) {
  s += ",\"offline\":" + String(offlineActive() ? "true" : "false");
  s += ",\"offline_source\":\"" + String(offlineSourceName()) + "\"";
  String err = ost.magic == OST_MAGIC ? String(ost.lastError) : String();
  err.replace("\"", "'");
  s += ",\"offline_error\":\"" + err + "\"";
  s += ",\"sd_card\":" + String(sdCardPresent() ? "true" : "false");
}
