// Sensors (SHT40), RTC (PCF8563), battery, charger (SY6974B), LED and buzzer.
#include "app.h"
#include <Wire.h>
#include <driver/rtc_io.h>

static const uint8_t ADDR_SHT40 = 0x44, ADDR_RTC = 0x51, ADDR_CHARGER = 0x6B;

void hwInit() {
  pinMode(PIN_LED, OUTPUT);
  ledSet(false);
  ledcSetup(0, 2700, 10);
  ledcAttachPin(PIN_BUZZER, 0);
  ledcWriteTone(0, 0);
  pinMode(PIN_BAT_EN, OUTPUT);
  digitalWrite(PIN_BAT_EN, LOW);
  analogReadResolution(12);
  // GPIOs held during deep sleep stay held after wake until released.
  gpio_hold_dis((gpio_num_t)PIN_LED);
  gpio_hold_dis((gpio_num_t)PIN_BAT_EN);
  gpio_hold_dis((gpio_num_t)PIN_SD_PWR);
  gpio_deep_sleep_hold_dis();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  Wire1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 100000);
}

// ---- SHT40 ------------------------------------------------------------------
static bool readSht40Raw(float &t, float &rh) {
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

static float cachedT = NAN, cachedRh = NAN;
static uint32_t cachedAt = 0;

bool readSht40(float &t, float &rh) {
  if (!readSht40Raw(t, rh)) return false;
  t += cfg.tempOffset;
  cachedT = t; cachedRh = rh; cachedAt = millis();
  return true;
}

bool tempCached(float &t, float &rh) {
  if (isnan(cachedT) || millis() - cachedAt > 30000) {
    if (!readSht40(t, rh)) return false;
    return true;
  }
  t = cachedT; rh = cachedRh;
  return true;
}

// ---- PCF8563 ----------------------------------------------------------------
static uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

bool readRtc(struct tm &tmv, bool &valid) {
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

bool writeRtc(time_t epoch) {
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

// timegm() for UTC without touching the TZ environment.
static time_t utcMktime(const struct tm &t) {
  int y = t.tm_year + 1900, m = t.tm_mon + 1;
  if (m <= 2) { y--; m += 12; }
  long days = 365L * y + y / 4 - y / 100 + y / 400 + (153 * (m - 3) + 2) / 5 + t.tm_mday - 719469;
  return (time_t)days * 86400 + t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec;
}

bool rtcEpoch(time_t &out) {
  struct tm tmv;
  bool valid = false;
  if (!readRtc(tmv, valid) || !valid) return false;
  out = utcMktime(tmv);
  return true;
}

// ---- Battery and charger ----------------------------------------------------
uint32_t readBatteryMv() {
  digitalWrite(PIN_BAT_EN, HIGH);
  delay(5);
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
  digitalWrite(PIN_BAT_EN, LOW);
  return (sum / 8) * 2;  // 10k/10k divider
}

// Resting LiPo voltage to charge, piecewise linear. Rough: under load or
// while charging the voltage reads high.
int batteryPct(uint32_t mv) {
  static const uint16_t pts[][2] = {{3300, 0}, {3600, 10}, {3700, 25}, {3800, 50},
                                    {3900, 65}, {4000, 80}, {4100, 92}, {4200, 100}};
  if (mv <= pts[0][0]) return 0;
  for (size_t i = 1; i < sizeof(pts) / sizeof(pts[0]); i++)
    if (mv <= pts[i][0])
      return pts[i - 1][1] + (int)(mv - pts[i - 1][0]) * (pts[i][1] - pts[i - 1][1]) / (pts[i][0] - pts[i - 1][0]);
  return 100;
}

// SY6974B (BQ25601-compatible) REG08 system status:
// bits 7:5 VBUS_STAT, 4:3 CHRG_STAT, 2 PG_STAT.
Charger readCharger() {
  static int8_t present = -1;  // probe once: an absent chip costs a bus timeout per read
  Charger c{false, 0, 0, 0, false};
  if (present == 0) return c;
  Wire1.beginTransmission(ADDR_CHARGER);
  Wire1.write(0x08);
  if (Wire1.endTransmission(false) != 0) { if (present < 0) present = 0; return c; }
  present = 1;
  if (Wire1.requestFrom((int)ADDR_CHARGER, 1) != 1) return c;
  c.raw = Wire1.read();
  c.ok = true;
  c.vbus = c.raw >> 5;
  c.chg = (c.raw >> 3) & 3;
  c.pg = c.raw & 0x04;
  return c;
}

// Boards without the I2C charger (this unit has none on GPIO39/40; earlier
// revisions use an ETA6003): the CH340C runs from USB 5V, so its TX line (our
// RX, GPIO44) idles high only with USB plugged in. Unpowered, its input clamp
// pulls the line low against our pull-up.
bool usbPowered() {
  Charger c = readCharger();
  if (c.ok) return c.pg || c.vbus != 0;
  return gpio_get_level((gpio_num_t)44) == 1;
}

const char *usbPowerSource() { return readCharger().ok ? "charger" : "uart_rx"; }

const char *vbusName(uint8_t v) {
  static const char *const n[] = {"none", "sdp", "cdp", "dcp", "reserved", "unknown", "nonstandard", "otg"};
  return n[v & 7];
}
const char *chgName(uint8_t c) {
  static const char *const n[] = {"not_charging", "precharge", "fast", "done"};
  return n[c & 3];
}

// ---- LED --------------------------------------------------------------------
static bool ledOn = false;
static uint16_t ledOnMs = 0, ledOffMs = 0, ledLeft = 0;  // ledLeft 0 with a pattern = forever
static bool ledBlinking = false, ledForever = false;
static uint32_t ledNext = 0;

static void ledWrite(bool on) { ledOn = on; digitalWrite(PIN_LED, on ? LOW : HIGH); }
void ledSet(bool on) { ledBlinking = false; ledWrite(on); }
void ledPattern(uint16_t onMs, uint16_t offMs, uint16_t count) {
  if (!onMs) return ledSet(false);
  ledOnMs = onMs; ledOffMs = offMs ? offMs : onMs;
  ledForever = count == 0;
  ledLeft = count;
  ledBlinking = true;
  ledWrite(true);
  ledNext = millis() + ledOnMs;
}
static void ledService() {
  if (!ledBlinking || (int32_t)(millis() - ledNext) < 0) return;
  if (ledOn) {
    ledWrite(false);
    if (!ledForever && --ledLeft == 0) { ledBlinking = false; return; }
    ledNext = millis() + ledOffMs;
  } else {
    ledWrite(true);
    ledNext = millis() + ledOnMs;
  }
}

// ---- Buzzer (LEDC PWM, stepped from the main loop) --------------------------
static const int MAX_NOTES = 64;
static uint16_t notesHz[MAX_NOTES], notesMs[MAX_NOTES];
static int noteCount = 0, noteIdx = 0;
static uint32_t noteUntil = 0;
static bool buzzing = false;

static void startNote() {
  ledcWriteTone(0, notesHz[noteIdx]);
  noteUntil = millis() + notesMs[noteIdx];
  buzzing = true;
}
void buzzTone(uint16_t hz, uint16_t ms) {
  notesHz[0] = hz; notesMs[0] = min<uint16_t>(ms, 5000);
  noteCount = 1; noteIdx = 0;
  startNote();
}
bool buzzMelody(const uint8_t *p, size_t n) {
  if (n == 0 || n > MAX_NOTES) return false;
  for (size_t i = 0; i < n; i++) {
    notesHz[i] = p[4 * i] | (p[4 * i + 1] << 8);
    notesMs[i] = min<uint16_t>(p[4 * i + 2] | (p[4 * i + 3] << 8), 5000);
  }
  noteCount = n; noteIdx = 0;
  startNote();
  return true;
}
static void buzzService() {
  if (!buzzing || (int32_t)(millis() - noteUntil) < 0) return;
  if (++noteIdx < noteCount) return startNote();
  ledcWriteTone(0, 0);
  buzzing = false;
}

void hwService() {
  ledService();
  buzzService();
}

// Keep the LED off and battery/SD switches open through deep sleep.
void hwPrepareSleep() {
  ledcWriteTone(0, 0);
  digitalWrite(PIN_LED, HIGH);
  digitalWrite(PIN_BAT_EN, LOW);
  pinMode(PIN_SD_PWR, OUTPUT);
  digitalWrite(PIN_SD_PWR, LOW);
  gpio_hold_en((gpio_num_t)PIN_LED);
  gpio_hold_en((gpio_num_t)PIN_BAT_EN);
  gpio_hold_en((gpio_num_t)PIN_SD_PWR);
  gpio_deep_sleep_hold_en();
}
