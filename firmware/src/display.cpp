// Panel, framebuffers, refresh policy and frame persistence.
#include "app.h"
#include <SPI.h>
#include <LittleFS.h>
#include <esp_task_wdt.h>
#include "panel.h"
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <WiFi.h>

static Uc8179 epd(PIN_EPD_CS, PIN_EPD_DC, PIN_EPD_RST, PIN_EPD_BUSY);
static SPIClass epdSpi(HSPI);
SPIClass &sharedSpi() { return epdSpi; }  // the SD card is on the same bus

GFXcanvas1 *canvas = nullptr;
uint8_t *greyBuf = nullptr;
uint8_t *pixBuf = nullptr;
bool greyActive = false;
bool firstDraw = true;
uint32_t partialsSinceFull = 0, framesDrawn = 0;

static uint32_t lastRefreshMs = 0, lastChangeMs = 0;
static bool dirty = false;           // canvas differs from the saved frame
static bool panelMatches = true;     // the panel shows the canvas (false after a MODE_NONE draw)

// Panel SPI clock. The UC8179 write cycle is specified down to 100 ns.
static const uint32_t EPD_SPI_HZ = 10000000;

// Runs every millisecond while the panel is busy (1-3.5 s per refresh): keep
// LED patterns and melodies going and the watchdog fed.
static void busyCallback() {
  esp_task_wdt_reset();
  hwService();
}

bool displayInit() {
  pixBuf = (uint8_t *)ps_malloc(GREY_BYTES);
  greyBuf = (uint8_t *)ps_malloc(GREY_BYTES);
  epdSpi.begin(PIN_EPD_SCK, PIN_SPI_MISO, PIN_EPD_MOSI, -1);
  epd.begin(epdSpi, EPD_SPI_HZ);
  epd.setBusyCallback(busyCallback);
  // GFXcanvas1 mallocs its 48 KB buffer; with PSRAM enabled, it lands in PSRAM.
  canvas = new GFXcanvas1(W, H);
  if (!LittleFS.begin(true)) sendLog("littlefs mount failed; frames will not persist");
  return canvas && canvas->getBuffer() && pixBuf && greyBuf;
}

// ---- Ghosting map ----------------------------------------------------------
// Partial refreshes leave ghosts where they draw, so count them per 80x80 cell.
// When a cell the next partial touches has had fullEvery of them, clean it
// with the full waveform: only that area of the panel flashes (an "area
// clean"), unless it covers most of the screen. With cleanDelayS the draw
// goes out as a partial first and the clean waits until the screen has been
// quiet that long, so updates stay fast.
static const int CELL = 80, GW = W / CELL, GH = H / CELL;
static uint16_t ghost[GH][GW];

struct Rect {
  int x0 = W, y0 = H, x1 = 0, y1 = 0;  // empty
  bool empty() const { return x1 <= x0 || y1 <= y0; }
  uint32_t area() const { return empty() ? 0 : (uint32_t)(x1 - x0) * (y1 - y0); }
  void add(const Rect &o) {
    if (o.empty()) return;
    x0 = min(x0, o.x0); y0 = min(y0, o.y0); x1 = max(x1, o.x1); y1 = max(y1, o.y1);
  }
  bool contains(const Rect &o) const { return o.empty() || (x0 <= o.x0 && y0 <= o.y0 && x1 >= o.x1 && y1 >= o.y1); }
};
static Rect rectOf(int x, int y, int w, int h) { Rect r; r.x0 = x; r.y0 = y; r.x1 = x + w; r.y1 = y + h; return r; }
// The cells a region touches, as pixels.
static Rect cellsOf(int x, int y, int w, int h) {
  return rectOf(x / CELL * CELL, y / CELL * CELL, (x + w + CELL - 1) / CELL * CELL - x / CELL * CELL,
                (y + h + CELL - 1) / CELL * CELL - y / CELL * CELL);
}
// Areas bigger than this get a whole-screen refresh: about as quick, and the
// whole panel gets cleaned.
static const uint32_t AREA_MAX = (uint32_t)W * H / 2;
static Rect pendingClean;  // worn cells waiting for a deferred clean

static void ghostReset() { memset(ghost, 0, sizeof(ghost)); }
template <typename F>
static void forCells(int x, int y, int w, int h, F f) {
  for (int cy = y / CELL; cy <= (y + h - 1) / CELL && cy < GH; cy++)
    for (int cx = x / CELL; cx <= (x + w - 1) / CELL && cx < GW; cx++) f(ghost[cy][cx]);
}
uint16_t ghostMax() {
  uint16_t m = 0;
  for (auto &row : ghost)
    for (uint16_t v : row) m = max(m, v);
  return m;
}
bool cleanPending() { return !pendingClean.empty(); }

// Cold panels ghost more and refresh slower; the panel's fast waveforms are
// specified for 0-50 C. Returns the partial budget per cell, 0 = no partials.
static int partialBudget() {
  float t, rh;
  if (!cfg.adaptive || !tempCached(t, rh)) return cfg.fullEvery;
  if (t < 0) return 0;
  if (t < 10) return max(1, cfg.fullEvery / 2);
  return cfg.fullEvery;
}
// Waveform for full refreshes: forced 90 C (fast, as GxEPD2 did). Below 10 C
// use the controller's own sensor instead, which picks the low-temperature
// waveform.
static int16_t fullWaveform() {
  if (cfg.fullTemp) return cfg.fullTemp;
  float t, rh;
  if (cfg.adaptive && tempCached(t, rh) && t < 10) return -1;
  return 90;
}

static bool panelGrey = false;  // the panel shows greyBuf, from a grey refresh

static void fullDone() {
  partialsSinceFull = 0;
  firstDraw = false;
  ghostReset();
  pendingClean = Rect();
}

static uint8_t doFull(const uint8_t *fb) {
  epd.full(fb, fullWaveform());
  epd.powerOff();
  fullDone();
  panelGrey = false;
  return MODE_FULL;
}

// Full waveform inside r only. Cells wholly inside r start counting again.
static uint8_t doArea(const uint8_t *fb, const Rect &r) {
  if (r.area() > AREA_MAX) return doFull(fb);
  bool ok = epd.fullArea(fb, r.x0, r.y0, r.x1 - r.x0, r.y1 - r.y0, fullWaveform());
  epd.powerOff();
  if (!ok) {  // the panel needed a whole-screen refresh
    fullDone();
    panelGrey = false;
    return MODE_FULL;
  }
  for (int cy = 0; cy < GH; cy++)
    for (int cx = 0; cx < GW; cx++)
      if (r.contains(rectOf(cx * CELL, cy * CELL, CELL, CELL))) ghost[cy][cx] = 0;
  if (r.contains(pendingClean)) pendingClean = Rect();
  return REFRESH_AREA;
}

static uint8_t doPartial(const uint8_t *fb, int x, int y, int w, int h) {
  // 110 C selects the panel's fast OTP waveform, as GxEPD2 did.
  if (!epd.partial(fb, x, y, w, h, cfg.partialTemp ? cfg.partialTemp : 110, fullWaveform())) {
    epd.powerOff();
    fullDone();
    panelGrey = false;
    return MODE_FULL;
  }
  partialsSinceFull++;
  forCells(x, y, w, h, [](uint16_t &c) { if (c < 65535) c++; });
  return MODE_PARTIAL;
}

// Grey refreshes always use the full grey waveform; a region refreshes only
// its own window, if the rest of the panel already shows greyBuf.
static uint8_t doGrey(uint8_t mode, int x, int y, int w, int h, bool wasMatching) {
  int x0 = x & ~7, x1 = min((x + w + 7) & ~7, W);
  bool whole = mode == MODE_FULL || !panelGrey || !wasMatching || (uint32_t)(x1 - x0) * h > AREA_MAX;
  if (whole) epd.grey(greyBuf);
  else epd.greyArea(greyBuf, x0, y, x1 - x0, h);
  epd.powerOff();
  if (whole) fullDone();
  panelGrey = true;
  return whole ? REFRESH_GREY : REFRESH_GREY_AREA;
}

// Returns the refresh actually used.
uint8_t refresh(uint8_t mode, int x, int y, int w, int h) {
  if (mode == MODE_NONE) { panelMatches = false; return MODE_NONE; }
  bool wasMatching = panelMatches;
  lastRefreshMs = millis();
  panelMatches = true;
  if (greyActive) return doGrey(mode, x, y, w, h, wasMatching);
  const uint8_t *fb = canvas->getBuffer();
  if (mode == MODE_FULL || firstDraw) return doFull(fb);
  if (mode == MODE_AUTO) {
    int budget = partialBudget();
    uint16_t worst = 0;
    forCells(x, y, w, h, [&](uint16_t &c) { worst = max(worst, c); });
    if (budget == 0 || worst >= budget) {
      Rect r = cellsOf(x, y, w, h);
      // Defer the clean while the cells can take more partials; never twice
      // the budget, and not offline, where the device may sleep before it.
      if (budget && cfg.cleanDelayS && !offlineActive() && worst < 2 * budget) {
        pendingClean.add(r);
        return doPartial(fb, x, y, w, h);
      }
      r.add(pendingClean);  // clean everything that is due in one go
      return doArea(fb, r);
    }
  }
  return doPartial(fb, x, y, w, h);
}

uint8_t refreshBanner(int y, int h, bool full) {
  if (firstDraw || !panelMatches) return refresh(MODE_FULL, 0, 0, W, H);
  if (greyActive) return refresh(MODE_PARTIAL, 0, y, W, h);  // grey window
  lastRefreshMs = millis();
  if (full) return doArea(canvas->getBuffer(), rectOf(0, y, W, h));
  return doPartial(canvas->getBuffer(), 0, y, W, h);
}

// ---- Framebuffer helpers ---------------------------------------------------
// Copy (or XOR) a 1bpp region (1 = black, MSB first, rows padded to bytes) into
// the canvas. x is a multiple of 8; a partial last byte keeps pixels right of it.
void blitRegion(int x, int y, int w, int h, const uint8_t *bits, bool xorMode) {
  uint8_t *fb = canvas->getBuffer();
  const int stride = (w + 7) / 8, full = w / 8, rem = w % 8;
  const uint8_t mask = rem ? (uint8_t)(0xFF << (8 - rem)) : 0;
  for (int row = 0; row < h; row++) {
    uint8_t *dst = fb + (y + row) * (W / 8) + x / 8;
    const uint8_t *src = bits + row * stride;
    if (xorMode) {
      for (int i = 0; i < full; i++) dst[i] ^= src[i];
      if (rem) dst[full] ^= src[full] & mask;
    } else {
      memcpy(dst, src, full);
      if (rem) dst[full] = (dst[full] & ~mask) | (src[full] & mask);
    }
  }
}

// Copy (or XOR) a 2bpp region into the grey buffer. x and w multiples of 8.
void greyBlit(int x, int y, int w, int h, const uint8_t *bits, bool xorMode) {
  const int stride = w / 4;
  for (int row = 0; row < h; row++) {
    uint8_t *dst = greyBuf + (y + row) * (W / 4) + x / 4;
    const uint8_t *src = bits + row * stride;
    if (xorMode) for (int i = 0; i < stride; i++) dst[i] ^= src[i];
    else memcpy(dst, src, stride);
  }
}

// Canvas region (1bpp) into the grey buffer: black -> 0, white -> 3.
void canvasToGrey(int x, int y, int w, int h) {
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
void greyToCanvas() {
  uint8_t *fb = canvas->getBuffer();
  for (uint32_t i = 0; i < FB_BYTES; i++) {
    uint8_t a = greyBuf[2 * i], b = greyBuf[2 * i + 1], out = 0;
    for (int k = 0; k < 4; k++) out |= ((a >> (6 - 2 * k)) & 2) ? 0 : (0x80 >> k);
    for (int k = 0; k < 4; k++) out |= ((b >> (6 - 2 * k)) & 2) ? 0 : (0x08 >> k);
    fb[i] = out;
  }
}

uint32_t fbCrc(bool grey) {
  return grey ? crc32Update(0, greyBuf, GREY_BYTES) : crc32Update(0, canvas->getBuffer(), FB_BYTES);
}

bool panelPowered() { return epd.powered(); }

void panelAssumeCanvas() {
  if (greyActive) return;  // grey refreshes are always full; nothing to restore
  epd.assumeShown(canvas->getBuffer());
  firstDraw = false;
  panelMatches = true;
}

// Panel off before deep sleep. The RST line also switches panel power, and
// it floats low (100k pull-down) while the ESP32 sleeps.
void panelSleep() {
  epd.hibernate();
  digitalWrite(PIN_EPD_RST, LOW);
}

// ---- Persistence -----------------------------------------------------------
// The last frame lives in LittleFS so a reboot restores the framebuffer
// without redrawing (the panel still shows it), and so deep-sleep wakes can do
// partial refreshes. Saved PackBits-compressed, written to a temp file and
// renamed so a power cut leaves the old frame.
static const char *FRAME_PATH = "/frame.bin", *FRAME_TMP = "/frame.tmp";
struct FrameHeader { char magic[4]; uint8_t grey, pad[3]; uint32_t rawLen, crc, packedLen; };

static size_t packbitsEncode(const uint8_t *src, size_t n, uint8_t *dst, size_t cap) {
  size_t i = 0, o = 0;
  while (i < n) {
    size_t run = 1;
    while (i + run < n && run < 128 && src[i + run] == src[i]) run++;
    if (run >= 3) {
      if (o + 2 > cap) return 0;
      dst[o++] = (uint8_t)(257 - run);
      dst[o++] = src[i];
      i += run;
      continue;
    }
    size_t start = i;
    while (i < n && i - start < 128) {
      if (i + 2 < n && src[i] == src[i + 1] && src[i] == src[i + 2]) break;
      i++;
    }
    size_t lit = i - start;
    if (o + 1 + lit > cap) return 0;
    dst[o++] = (uint8_t)(lit - 1);
    memcpy(dst + o, src + start, lit);
    o += lit;
  }
  return o;
}
bool packbitsDecode(const uint8_t *src, uint32_t srcLen, uint8_t *dst, uint32_t dstLen) {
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

bool saveFrame() {
  const uint8_t *raw = greyActive ? greyBuf : canvas->getBuffer();
  uint32_t rawLen = greyActive ? GREY_BYTES : FB_BYTES;
  size_t cap = GREY_BYTES;
  uint8_t *packed = (uint8_t *)ps_malloc(cap + cap / 64);
  if (!packed) return false;
  size_t n = packbitsEncode(raw, rawLen, packed, cap + cap / 64);
  FrameHeader h{{'R', 'T', 'F', '2'}, (uint8_t)greyActive, {0, 0, 0}, rawLen, crc32Update(0, raw, rawLen), (uint32_t)n};
  bool ok = false;
  File f = LittleFS.open(FRAME_TMP, "w");
  if (f) {
    ok = f.write((const uint8_t *)&h, sizeof(h)) == sizeof(h) && f.write(packed, n) == n;
    f.close();
    ok = ok && LittleFS.rename(FRAME_TMP, FRAME_PATH);
  }
  free(packed);
  if (ok) dirty = false;
  return ok;
}

bool loadFrame() {
  File f = LittleFS.open(FRAME_PATH, "r");
  if (!f) return false;
  FrameHeader h;
  bool ok = f.read((uint8_t *)&h, sizeof(h)) == sizeof(h) && memcmp(h.magic, "RTF2", 4) == 0 &&
            h.rawLen == (h.grey ? GREY_BYTES : FB_BYTES) && h.packedLen <= GREY_BYTES + GREY_BYTES / 64;
  uint8_t *packed = ok ? (uint8_t *)ps_malloc(h.packedLen) : nullptr;
  ok = ok && packed && f.read(packed, h.packedLen) == h.packedLen &&
       packbitsDecode(packed, h.packedLen, pixBuf, h.rawLen) && crc32Update(0, pixBuf, h.rawLen) == h.crc;
  f.close();
  free(packed);
  if (!ok) return false;
  if (h.grey) {
    memcpy(greyBuf, pixBuf, GREY_BYTES);
    greyActive = true;
    greyToCanvas();
  } else {
    memcpy(canvas->getBuffer(), pixBuf, FB_BYTES);
    greyActive = false;
  }
  dirty = false;
  return true;
}

void contentChanged(bool panelUpdated) {
  dirty = true;
  lastChangeMs = millis();
  if (panelUpdated) panelMatches = true;
}

// Idle work: panel power off, local full refresh, debounced frame save.
void displayService() {
  if (cfg.panelIdleMs && epd.powered() && millis() - lastRefreshMs > cfg.panelIdleMs) epd.powerOff();
  if (localFullRefresh) {
    localFullRefresh = false;
    refresh(MODE_FULL, 0, 0, W, H);
  }
  // Deferred clean, once the screen has been quiet. Not while the canvas has
  // undisplayed changes (MODE_NONE draws): they would appear only in the area.
  if (cleanPending() && (greyActive || !panelMatches || firstDraw)) {
    if (greyActive || firstDraw) pendingClean = Rect();
  } else if (cleanPending() && millis() - lastRefreshMs > cfg.cleanDelayS * 1000UL && linkIdle()) {
    lastRefreshMs = millis();
    doArea(canvas->getBuffer(), pendingClean);
  }
  // Save once content has been stable for 15 s, and only when the panel shows
  // the canvas (the frame is the base for partials after deep sleep).
  if (dirty && panelMatches && millis() - lastChangeMs > 15000 && linkIdle())
    if (!saveFrame()) { dirty = false; sendLog("frame save failed"); }
}

// ---- Text -------------------------------------------------------------------
void drawCentered(const char *s, int y, const GFXfont *font) {
  canvas->setFont(font);
  int16_t bx, by;
  uint16_t bw, bh;
  canvas->getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  canvas->setCursor((W - bw) / 2 - bx, y);
  canvas->print(s);
}

void drawBootScreen() {
  greyActive = false;
  canvas->fillScreen(C_WHITE);
  canvas->setTextColor(C_BLACK);
  drawCentered("reTerminal USB display", 200, &FreeSansBold18pt7b);
  String line = String("fw ") + FW_VERSION + "  -  waiting for host on USB";
  drawCentered(line.c_str(), 250, &FreeSans12pt7b);
  drawCentered(WiFi.macAddress().c_str(), 290, &FreeSans12pt7b);
  refresh(MODE_FULL, 0, 0, W, H);
}
