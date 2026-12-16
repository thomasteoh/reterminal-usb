// Shared declarations for the reTerminal E1001 USB display firmware.
// See ../../PROTOCOL.md for the wire format.
#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>

#define FW_VERSION "0.5.3"
#define PROTO_VERSION 6  // 2: FB_CRC, timing in DRAW ACK; 3: 4-level grey;
                         // 4: XOR draws, gestures, melodies, LED patterns, SETTINGS, offline modes
                         // 5: zlib draws; 6: area cleans, grey region draws

// ---- Pins (Seeed E1001 V1.2 schematic) -------------------------------------
static const int PIN_EPD_SCK = 7, PIN_SPI_MISO = 8, PIN_EPD_MOSI = 9, PIN_EPD_CS = 10;
// EPD RST also drives the EN of the panel's TPS22916 load switch: low = panel unpowered.
static const int PIN_EPD_DC = 11, PIN_EPD_RST = 12, PIN_EPD_BUSY = 13;
static const int PIN_SD_CS = 14, PIN_SD_DET = 15, PIN_SD_PWR = 16;  // DET low = card in, PWR high = on
static const int PIN_KEY_GREEN = 3, PIN_KEY_MIDDLE = 4, PIN_KEY_LEFT = 5;  // active low, external pull-ups
static const int PIN_LED = 6;      // active low
static const int PIN_BUZZER = 45;  // high = on (BC817)
static const int PIN_I2C_SDA = 19, PIN_I2C_SCL = 20;    // SHT40 0x44, PCF8563 0x51
static const int PIN_I2C1_SDA = 39, PIN_I2C1_SCL = 40;  // SY6974B charger 0x6B
static const int PIN_BAT_ADC = 1, PIN_BAT_EN = 21;

static const int W = 800, H = 480;
static const uint32_t FB_BYTES = W * H / 8, GREY_BYTES = W * H / 4;

// ---- Protocol -------------------------------------------------------------
enum : uint8_t {
  T_PING = 0x01, T_INFO = 0x02, T_STATUS = 0x03, T_FB_CRC = 0x04,
  T_DRAW = 0x10, T_REFRESH = 0x11, T_CLEAR = 0x12,
  T_LED = 0x20, T_BUZZ = 0x21, T_SET_TIME = 0x22, T_CONFIG = 0x23, T_SETTINGS = 0x24,
  // device -> host
  T_ACK = 0x80, T_INFO_R = 0x82, T_STATUS_R = 0x83, T_HELLO = 0x84, T_ONLINE = 0x85,
  T_SETTINGS_R = 0x86, T_EVENT_BUTTON = 0x90, T_LOG = 0x91,
};
enum : uint8_t {
  ST_OK = 0, ST_BAD_CRC = 1, ST_BAD_LEN = 2, ST_UNKNOWN = 3,
  ST_BAD_ARGS = 4, ST_DECODE = 5, ST_NO_MEM = 6, ST_STALE = 7,
};
enum : uint8_t { MODE_AUTO = 0, MODE_FULL = 1, MODE_PARTIAL = 2, MODE_NONE = 3 };
// Refresh actually used, as reported in ACKs: MODE_FULL, MODE_PARTIAL or these.
enum : uint8_t { REFRESH_GREY = 4, REFRESH_AREA = 5, REFRESH_GREY_AREA = 6 };
static const uint8_t FLAG_PACKBITS = 0x01, FLAG_GREY2 = 0x02, FLAG_XOR = 0x04, FLAG_ZLIB = 0x08;
static const uint32_t MAX_PAYLOAD = 128 * 1024;

// Button event kinds. COMBO's key field is a bitmask of the keys involved.
enum : uint8_t { BTN_SHORT = 0, BTN_LONG = 1, BTN_DOUBLE = 2, BTN_HOLD = 3, BTN_REPEAT = 4, BTN_COMBO = 5 };
enum : uint8_t { KEY_GREEN = 0, KEY_MIDDLE = 1, KEY_LEFT = 2 };

// ---- link.cpp: framing over UART0 ------------------------------------------
bool linkInit();  // false if the receive buffer could not be allocated
uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n);
void sendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint32_t len);  // thread-safe
void sendAck(uint8_t seq, uint8_t status, const char *msg = nullptr);
void sendText(uint8_t type, uint8_t seq, const String &s);
void sendLog(const char *fmt, ...);
void linkPoll();   // read UART, dispatch valid frames to onFrame()
bool linkIdle();   // no half-received frame and nothing waiting
extern uint32_t crcErrors;
// main.cpp
void onFrame(uint8_t type, uint8_t seq, const uint8_t *p, uint32_t len);
extern uint32_t lastHostMs;

// ---- settings.cpp: persisted configuration (NVS) ---------------------------
enum : uint8_t { SLEEP_BATTERY = 0, SLEEP_ALWAYS = 1, SLEEP_NEVER = 2 };
enum : uint8_t { SRC_AUTO = 0, SRC_CLOCK = 1, SRC_SD = 2, SRC_WIFI = 3 };
struct Settings {
  uint16_t fullEvery = 10;        // partials per screen cell before a full refresh
  uint16_t offlineAfterS = 0;     // 0 = never go offline
  int16_t utcOffsetMin = 0;
  float tempOffset = 0;           // added to the SHT40 reading
  uint8_t sleep = SLEEP_BATTERY;  // deep sleep while offline
  uint8_t offlineSource = SRC_AUTO;
  bool clock = true;              // offline banner shows the time, updated each minute
  uint16_t clockFullEvery = 60;   // banner partials before a full refresh
  bool localButtons = true;       // green+left combo = full refresh on the device
  bool adaptive = true;           // temperature-aware refresh policy
  int16_t partialTemp = 0;        // forced waveform temperature for partials (0 = driver's 110)
  int16_t fullTemp = 0;           // ... for full refreshes (0 = driver's 90, -1 = internal sensor)
  uint16_t panelIdleMs = 3000;    // turn panel power off this long after a partial (0 = never)
  uint16_t cpuMhz = 240;          // CPU clock: 80, 160 or 240 (Wi-Fi fetches always run at 240)
  uint16_t cleanDelayS = 10;      // worn cells: partial now, clean them after this much quiet (0 = clean at once)
  uint16_t slideS = 300;          // SD slideshow interval
  uint16_t sdLogS = 0;            // append sensors to /log.csv on the card (0 = off)
  String wifiSsid, wifiPass, trmnlUrl, trmnlKey;
};
extern Settings cfg;
void settingsLoad();
void applyCpuClock();  // set the CPU to cfg.cpuMhz
void settingsSave();
bool settingsApplyJson(const uint8_t *p, size_t n, String &err);
String settingsJson();  // secrets redacted
bool hostStale();       // panel shows something the host did not draw
void setHostStale(bool v);

// ---- hw.cpp: sensors, RTC, battery, charger, LED, buzzer -------------------
void hwInit();
bool readSht40(float &t, float &rh);   // offset applied
bool tempCached(float &t, float &rh);  // at most 30 s old
bool readRtc(struct tm &tmv, bool &valid);
bool writeRtc(time_t epoch);
bool rtcEpoch(time_t &out);  // UTC, false if the clock is not valid
uint32_t readBatteryMv();
int batteryPct(uint32_t mv);
struct Charger { bool ok; uint8_t raw; uint8_t vbus; uint8_t chg; bool pg; };
Charger readCharger();
bool usbPowered();  // VBUS present (charger status, else the UART RX idle level)
const char *usbPowerSource();
const char *vbusName(uint8_t v);
const char *chgName(uint8_t c);
void ledSet(bool on);
void ledPattern(uint16_t onMs, uint16_t offMs, uint16_t count);
void buzzTone(uint16_t hz, uint16_t ms);
bool buzzMelody(const uint8_t *pairs, size_t n);  // n notes of (hz u16, ms u16); hz 0 = rest
void hwService();
void hwPrepareSleep();

// ---- buttons.cpp -----------------------------------------------------------
struct ButtonEvent { uint8_t key; uint8_t kind; uint16_t ms; };
void buttonsInit();
bool buttonPoll(ButtonEvent &e);  // events for on-device handling (offline mode)
extern volatile bool localFullRefresh;

// ---- display.cpp -----------------------------------------------------------
extern GFXcanvas1 *canvas;  // 1bpp, MSB first, bit set = black (the wire format)
extern uint8_t *greyBuf;    // 2bpp, 0 black .. 3 white
extern uint8_t *pixBuf;     // decode scratch, GREY_BYTES
extern bool greyActive;
extern bool firstDraw;
extern uint32_t partialsSinceFull, framesDrawn;
static const uint16_t C_BLACK = 1, C_WHITE = 0;
bool displayInit();
uint8_t refresh(uint8_t mode, int x, int y, int w, int h);
uint8_t refreshBanner(int y, int h, bool full);  // offline banner strip, forced partial or full
void blitRegion(int x, int y, int w, int h, const uint8_t *bits, bool xorMode);
void canvasToGrey(int x, int y, int w, int h);
void greyToCanvas();
uint32_t fbCrc(bool grey);
void displayService();
void contentChanged(bool panelUpdated);  // host or device drew: schedule a save
bool saveFrame();
bool loadFrame();
void panelAssumeCanvas();  // the panel already shows the canvas: allow partials after a cold boot
void panelSleep();
bool panelPowered();
uint16_t ghostMax();
bool cleanPending();  // worn cells wait for a deferred clean
void greyBlit(int x, int y, int w, int h, const uint8_t *bits, bool xorMode);  // 2bpp region into greyBuf
void drawCentered(const char *s, int y, const GFXfont *font);
void drawBootScreen();
bool packbitsDecode(const uint8_t *src, uint32_t srcLen, uint8_t *dst, uint32_t dstLen);
class SPIClass;
SPIClass &sharedSpi();  // panel SPI bus, shared with the microSD slot

// ---- offline.cpp -----------------------------------------------------------
void offlineEnter();
void offlineService();
void offlineExit();
void deviceDrew();  // main.cpp: the device put its own content on the panel
bool offlineActive();
const char *offlineSourceName();
bool offlineWakeCycle();  // setup(): continue an offline cycle after deep sleep; true if it was one
void offlineStatus(String &s);  // appends ,"key":value pairs
void sdLogService();
bool sdCardPresent();
