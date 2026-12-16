// UC8179 / GDEY075T7 driver. See panel.h for what differs from GxEPD2_4G.
#include "panel.h"
#include "app.h"

// Grey levels (2 bits, 0 black .. 3 white) to the two controller planes,
// 4 pixels in, 4 bits out. Old plane (0x10): white, light grey = 1. New plane
// (0x13): white, dark grey = 1. Same mapping as GxEPD2_4G for bpp 2.
static uint8_t lutOld[256], lutNew[256];
// Staging block for SPI writes, in internal RAM.
static uint8_t blk[2048];

// 4-grey waveform, from GxEPD2_4G (GDEY075T7).
static const uint8_t LUT_VCOM[] = {
    0x00, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x60, 0x14, 0x14, 0x00, 0x00, 0x01, 0x00, 0x14, 0x0A, 0x00, 0x00, 0x01,
    0x00, 0x13, 0x0A, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t LUT_WW[] = {  // white
    0x40, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x90, 0x14, 0x14, 0x00, 0x00, 0x01, 0x10, 0x14, 0x0A, 0x00, 0x00, 0x01,
    0xA0, 0x13, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t LUT_BW[] = {  // light grey
    0x40, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x90, 0x14, 0x14, 0x00, 0x00, 0x01, 0x00, 0x14, 0x0A, 0x00, 0x00, 0x01,
    0x99, 0x0C, 0x01, 0x03, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t LUT_WB[] = {  // dark grey
    0x40, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x90, 0x14, 0x14, 0x00, 0x00, 0x01, 0x00, 0x14, 0x0A, 0x00, 0x00, 0x01,
    0x99, 0x0B, 0x04, 0x04, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t LUT_BB[] = {  // black
    0x80, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x90, 0x14, 0x14, 0x00, 0x00, 0x01, 0x20, 0x14, 0x0A, 0x00, 0x00, 0x01,
    0x50, 0x13, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

void Uc8179::begin(SPIClass &spi, uint32_t hz) {
  spi_ = &spi;
  settings_ = SPISettings(hz, MSBFIRST, SPI_MODE0);
  for (int b = 0; b < 256; b++) {
    uint8_t o = 0, n = 0;
    for (int k = 0; k < 4; k++) {
      uint8_t v = (b >> (6 - 2 * k)) & 3;
      o = (o << 1) | (v >> 1);
      n = (n << 1) | (v & 1);
    }
    lutOld[b] = o;
    lutNew[b] = n;
  }
  digitalWrite(cs_, HIGH);
  pinMode(cs_, OUTPUT);
  digitalWrite(dc_, HIGH);
  pinMode(dc_, OUTPUT);
  pinMode(busy_, INPUT);
  reset();
  mode_ = M_NONE;
  powered_ = false;
  bwBase_ = false;
}

// RST low also cuts the panel's supply (load switch), as with GxEPD2.
void Uc8179::reset() {
  digitalWrite(rst_, HIGH);
  pinMode(rst_, OUTPUT);
  delay(10);
  digitalWrite(rst_, LOW);
  delay(10);
  digitalWrite(rst_, HIGH);
  delay(10);
  hibernating_ = false;
}

void Uc8179::cmd(uint8_t c) {
  spi_->beginTransaction(settings_);
  digitalWrite(dc_, LOW);
  digitalWrite(cs_, LOW);
  spi_->transfer(c);
  digitalWrite(cs_, HIGH);
  digitalWrite(dc_, HIGH);
  spi_->endTransaction();
}

void Uc8179::data(uint8_t d) {
  spi_->beginTransaction(settings_);
  digitalWrite(cs_, LOW);
  spi_->transfer(d);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

void Uc8179::cmdData(uint8_t c, const uint8_t *d, size_t n) {
  cmd(c);
  spi_->beginTransaction(settings_);
  digitalWrite(cs_, LOW);
  spi_->writeBytes(d, n);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
}

// BUSY is low while the controller works. Sleep between polls so the CPU can
// idle, and let the caller step the LED and buzzer and feed the watchdog.
void Uc8179::waitBusy(const char *what, uint32_t timeoutMs) {
  delay(1);
  uint32_t t0 = millis();
  while (digitalRead(busy_) == LOW) {
    if (busyCb_) busyCb_();
    if (millis() - t0 > timeoutMs) {
      sendLog("panel busy timeout: %s", what);
      return;
    }
    delay(1);
  }
}

// Controller registers common to both modes (GxEPD2's _InitDisplay). A soft
// reset first clears TSFIX, grey LUTs and power state.
void Uc8179::initCommon() {
  if (hibernating_) {
    reset();
  } else {
    cmd(0x00); data(0x1e);  // PSR with RST_N = 0: soft reset
    delay(2);
    cmd(0x00); data(0x1f);
    delay(20);
  }
  powered_ = false;
  static const uint8_t pwr[] = {0x07, 0x07, 0x3f, 0x3f, 0x09};  // as in OTP
  static const uint8_t btst[] = {0x17, 0x17, 0x28, 0x17};
  static const uint8_t tres[] = {W >> 8, W & 0xFF, H >> 8, H & 0xFF};
  cmd(0x00); data(0x1f);  // PSR: KW mode, LUT from OTP
  cmdData(0x01, pwr, sizeof(pwr));
  cmdData(0x06, btst, sizeof(btst));
  cmdData(0x61, tres, sizeof(tres));
  cmd(0x15); data(0x00);                // DUSPI off
  cmd(0x50); data(0x29); data(0x07);    // CDI: N2OCP (new copied to old after refresh)
  cmd(0x60); data(0x22);                // TCON
  cmd(0xE3); data(0x22);                // PWS
}

void Uc8179::ensureBw() {
  if (mode_ == M_BW) return;
  initCommon();
  mode_ = M_BW;
  bwBase_ = false;
}

void Uc8179::ensureGrey() {
  if (mode_ == M_GREY) return;
  initCommon();
  cmd(0x00); data(0x3f);              // PSR: LUT from registers
  cmd(0x50); data(0x31); data(0x07);  // CDI: LUTBD
  cmd(0x82); data(0x30);              // VCOM DC -2.5 V, as in OTP
  cmdData(0x20, LUT_VCOM, sizeof(LUT_VCOM));
  cmdData(0x21, LUT_WW, sizeof(LUT_WW));
  cmdData(0x22, LUT_BW, sizeof(LUT_BW));
  cmdData(0x23, LUT_WB, sizeof(LUT_WB));
  cmdData(0x24, LUT_BB, sizeof(LUT_BB));
  cmdData(0x25, LUT_WW, sizeof(LUT_WW));
  mode_ = M_GREY;
  bwBase_ = false;
}

void Uc8179::selectWaveform(int16_t t) {
  if (t > 0) {
    cmd(0xE0); data(0x02);  // TSFIX
    cmd(0xE5); data((uint8_t)t);
  } else {
    cmd(0xE0); data(0x00);
    cmd(0x41); data(0x00);  // internal sensor
  }
}

void Uc8179::powerOn() {
  if (powered_) return;
  cmd(0x04);
  waitBusy("power on", 1000);
  powered_ = true;
}

void Uc8179::powerOff() {
  if (!powered_) return;
  cmd(0x02);
  waitBusy("power off", 1000);
  powered_ = false;
}

void Uc8179::hibernate() {
  powerOff();
  cmd(0x07); data(0xA5);  // deep sleep
  hibernating_ = true;
  mode_ = M_NONE;
  bwBase_ = false;
}

// Partial window (0x90); x and w on byte boundaries.
void Uc8179::setArea(int x, int y, int w, int h) {
  uint16_t xe = (x + w - 1) | 7, ye = y + h - 1;
  x &= ~7;
  const uint8_t d[] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(xe >> 8), (uint8_t)xe,
                       (uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(ye >> 8), (uint8_t)ye,
                       0x01};  // gates scan inside and outside the window (tested: both look the same)
  cmdData(0x90, d, sizeof(d));
}

// A region of fb into one controller plane. The controller wants 1 = white.
void Uc8179::writeBw(uint8_t command, const uint8_t *fb, int x, int y, int w, int h) {
  int x0 = x & ~7, x1 = min((x + w + 7) & ~7, W);
  int bytes = (x1 - x0) / 8;
  cmd(0x91);  // partial in
  setArea(x0, y, x1 - x0, h);
  cmd(command);
  spi_->beginTransaction(settings_);
  digitalWrite(cs_, LOW);
  size_t n = 0;
  for (int row = y; row < y + h; row++) {
    const uint8_t *src = fb + row * (W / 8) + x0 / 8;
    for (int i = 0; i < bytes; i++) {
      blk[n++] = ~src[i];
      if (n == sizeof(blk)) { spi_->writeBytes(blk, n); n = 0; }
    }
  }
  if (n) spi_->writeBytes(blk, n);
  digitalWrite(cs_, HIGH);
  spi_->endTransaction();
  cmd(0x92);  // partial out
}

void Uc8179::update(const char *what, uint32_t timeoutMs) {
  powerOn();
  cmd(0x12);
  waitBusy(what, timeoutMs);
}

void Uc8179::full(const uint8_t *fb, int16_t t) {
  ensureBw();
  writeBw(0x10, fb, 0, 0, W, H);  // old = new: every pixel gets the full waveform
  writeBw(0x13, fb, 0, 0, W, H);
  selectWaveform(t);
  update("full refresh", 10000);
  bwBase_ = true;
}

bool Uc8179::partial(const uint8_t *fb, int x, int y, int w, int h, int16_t t, int16_t fullT) {
  if (mode_ != M_BW || !bwBase_) {
    full(fb, fullT);
    return false;
  }
  writeBw(0x13, fb, x, y, w, h);
  selectWaveform(t);
  int x0 = x & ~7, x1 = min((x + w + 7) & ~7, W);
  setArea(x0, y, x1 - x0, h);  // as GxEPD2 does; partial mode stays off
  update("partial refresh", 10000);
  return true;  // N2OCP made old = new
}

// A rectangle of the grey buffer into both planes, inside the partial window.
void Uc8179::writeGrey(const uint8_t *g, int x, int y, int w, int h) {
  cmd(0x91);
  setArea(x, y, w, h);
  for (int plane = 0; plane < 2; plane++) {
    const uint8_t *lut = plane ? lutNew : lutOld;
    cmd(plane ? 0x13 : 0x10);
    spi_->beginTransaction(settings_);
    digitalWrite(cs_, LOW);
    size_t n = 0;
    for (int row = y; row < y + h; row++) {
      const uint8_t *src = g + row * (W / 4) + x / 4;
      for (int i = 0; i < w / 4; i += 2) {
        blk[n++] = (lut[src[i]] << 4) | lut[src[i + 1]];
        if (n == sizeof(blk)) { spi_->writeBytes(blk, n); n = 0; }
      }
    }
    if (n) spi_->writeBytes(blk, n);
    digitalWrite(cs_, HIGH);
    spi_->endTransaction();
  }
  cmd(0x92);
}

void Uc8179::grey(const uint8_t *g) {
  ensureGrey();
  writeGrey(g, 0, 0, W, H);
  update("grey refresh", 10000);
}

void Uc8179::greyArea(const uint8_t *g, int x, int y, int w, int h) {
  ensureGrey();
  writeGrey(g, x, y, w, h);
  cmd(0x91);
  setArea(x, y, w, h);
  update("grey area refresh", 10000);
  cmd(0x92);
}

bool Uc8179::fullArea(const uint8_t *fb, int x, int y, int w, int h, int16_t t) {
  if (mode_ != M_BW || !bwBase_) {
    full(fb, t);
    return false;
  }
  writeBw(0x10, fb, x, y, w, h);  // old = new inside: the full waveform for every pixel there
  writeBw(0x13, fb, x, y, w, h);
  selectWaveform(t);
  cmd(0x91);
  setArea(x, y, w, h);
  update("area refresh", 10000);
  cmd(0x92);
  return true;
}

void Uc8179::assumeShown(const uint8_t *fb) {
  ensureBw();
  writeBw(0x10, fb, 0, 0, W, H);
  writeBw(0x13, fb, 0, 0, W, H);
  bwBase_ = true;
}
