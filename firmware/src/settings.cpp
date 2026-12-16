// Persisted configuration. Stored in NVS so the device keeps its offline
// behaviour (and Wi-Fi fallback) across reboots and without a host.
#include "app.h"
#include <ArduinoJson.h>
#include <Preferences.h>

Settings cfg;
static Preferences prefs;
static bool stale = false;

static const char *const SLEEP_NAMES[] = {"battery", "always", "never"};
static const char *const SOURCE_NAMES[] = {"auto", "clock", "sd", "wifi"};

void settingsLoad() {
  prefs.begin("rt", true);
  cfg.fullEvery = prefs.getUShort("full_every", cfg.fullEvery);
  cfg.offlineAfterS = prefs.getUShort("offline_s", cfg.offlineAfterS);
  cfg.utcOffsetMin = prefs.getShort("utc_off", cfg.utcOffsetMin);
  cfg.tempOffset = prefs.getFloat("temp_off", cfg.tempOffset);
  cfg.sleep = prefs.getUChar("sleep", cfg.sleep);
  cfg.offlineSource = prefs.getUChar("src", cfg.offlineSource);
  cfg.clock = prefs.getBool("clock", cfg.clock);
  cfg.clockFullEvery = prefs.getUShort("clock_full", cfg.clockFullEvery);
  cfg.localButtons = prefs.getBool("local_btn", cfg.localButtons);
  cfg.adaptive = prefs.getBool("adaptive", cfg.adaptive);
  cfg.partialTemp = prefs.getShort("p_temp", cfg.partialTemp);
  cfg.fullTemp = prefs.getShort("f_temp", cfg.fullTemp);
  cfg.panelIdleMs = prefs.getUShort("idle_ms", cfg.panelIdleMs);
  cfg.slideS = prefs.getUShort("slide_s", cfg.slideS);
  cfg.cleanDelayS = prefs.getUShort("clean_delay_s", cfg.cleanDelayS);
  cfg.cpuMhz = prefs.getUShort("cpu_mhz", cfg.cpuMhz);
  cfg.sdLogS = prefs.getUShort("sdlog_s", cfg.sdLogS);
  cfg.wifiSsid = prefs.getString("wifi_ssid", "");
  cfg.wifiPass = prefs.getString("wifi_pass", "");
  cfg.trmnlUrl = prefs.getString("trmnl_url", "");
  cfg.trmnlKey = prefs.getString("trmnl_key", "");
  stale = prefs.getBool("stale", false);
  prefs.end();
  if (cfg.sleep > SLEEP_NEVER) cfg.sleep = SLEEP_BATTERY;
  if (cfg.offlineSource > SRC_WIFI) cfg.offlineSource = SRC_AUTO;
  if (cfg.fullEvery < 1) cfg.fullEvery = 1;
  if (cfg.cpuMhz != 80 && cfg.cpuMhz != 160) cfg.cpuMhz = 240;
}

// Preferences only writes keys whose value changed, so saving everything is cheap on flash.
void settingsSave() {
  prefs.begin("rt", false);
  prefs.putUShort("full_every", cfg.fullEvery);
  prefs.putUShort("offline_s", cfg.offlineAfterS);
  prefs.putShort("utc_off", cfg.utcOffsetMin);
  prefs.putFloat("temp_off", cfg.tempOffset);
  prefs.putUChar("sleep", cfg.sleep);
  prefs.putUChar("src", cfg.offlineSource);
  prefs.putBool("clock", cfg.clock);
  prefs.putUShort("clock_full", cfg.clockFullEvery);
  prefs.putBool("local_btn", cfg.localButtons);
  prefs.putBool("adaptive", cfg.adaptive);
  prefs.putShort("p_temp", cfg.partialTemp);
  prefs.putShort("f_temp", cfg.fullTemp);
  prefs.putUShort("idle_ms", cfg.panelIdleMs);
  prefs.putUShort("slide_s", cfg.slideS);
  prefs.putUShort("clean_delay_s", cfg.cleanDelayS);
  prefs.putUShort("cpu_mhz", cfg.cpuMhz);
  prefs.putUShort("sdlog_s", cfg.sdLogS);
  prefs.putString("wifi_ssid", cfg.wifiSsid);
  prefs.putString("wifi_pass", cfg.wifiPass);
  prefs.putString("trmnl_url", cfg.trmnlUrl);
  prefs.putString("trmnl_key", cfg.trmnlKey);
  prefs.end();
}

bool hostStale() { return stale; }
void setHostStale(bool v) {
  if (v == stale) return;
  stale = v;
  prefs.begin("rt", false);
  prefs.putBool("stale", v);
  prefs.end();
}

static int nameIndex(const char *const *names, int n, const char *v) {
  for (int i = 0; i < n; i++)
    if (v && strcmp(names[i], v) == 0) return i;
  return -1;
}

template <typename T>
static bool takeInt(JsonVariantConst v, T &out, long lo, long hi, const char *key, String &err) {
  if (v.isNull()) return true;
  if (!v.is<long>() || v.as<long>() < lo || v.as<long>() > hi) {
    err = String(key) + " must be an integer " + lo + ".." + hi;
    return false;
  }
  out = (T)v.as<long>();
  return true;
}
static bool takeBool(JsonVariantConst v, bool &out, const char *key, String &err) {
  if (v.isNull()) return true;
  if (!v.is<bool>()) { err = String(key) + " must be true or false"; return false; }
  out = v.as<bool>();
  return true;
}
static bool takeStr(JsonVariantConst v, String &out, size_t maxLen, const char *key, String &err) {
  if (v.isNull()) return true;
  if (!v.is<const char *>() || strlen(v.as<const char *>()) > maxLen) {
    err = String(key) + " must be a string of at most " + maxLen + " characters";
    return false;
  }
  out = v.as<const char *>();
  return true;
}

// Merge a JSON object into the settings. Validates everything before changing anything.
bool settingsApplyJson(const uint8_t *p, size_t n, String &err) {
  JsonDocument doc;
  if (deserializeJson(doc, p, n) || !doc.is<JsonObject>()) { err = "payload must be a JSON object"; return false; }
  if (doc["factory_reset"] == true) {
    cfg = Settings();
    prefs.begin("rt", false);
    prefs.clear();
    prefs.end();
    stale = false;
    return true;
  }
  Settings s = cfg;
  JsonObjectConst o = doc.as<JsonObjectConst>();
  for (JsonPairConst kv : o) {
    static const char *const known[] = {
        "full_every", "offline_after_s", "utc_offset_min", "temp_offset", "sleep", "offline_source",
        "clock", "clock_full_every", "local_buttons", "adaptive", "partial_temp", "full_temp",
        "panel_idle_ms", "clean_delay_s", "cpu_mhz", "slide_s", "sd_log_s", "wifi_ssid", "wifi_pass", "trmnl_url", "trmnl_key"};
    bool ok = false;
    for (const char *k : known) ok |= strcmp(k, kv.key().c_str()) == 0;
    if (!ok) { err = String("unknown setting ") + kv.key().c_str(); return false; }
  }
  if (!takeInt(o["full_every"], s.fullEvery, 1, 1000, "full_every", err)) return false;
  if (!takeInt(o["offline_after_s"], s.offlineAfterS, 0, 65535, "offline_after_s", err)) return false;
  if (!takeInt(o["utc_offset_min"], s.utcOffsetMin, -840, 840, "utc_offset_min", err)) return false;
  if (!o["temp_offset"].isNull()) {
    if (!o["temp_offset"].is<float>() || fabsf(o["temp_offset"].as<float>()) > 20) {
      err = "temp_offset must be a number -20..20";
      return false;
    }
    s.tempOffset = o["temp_offset"].as<float>();
  }
  if (!o["sleep"].isNull()) {
    int i = nameIndex(SLEEP_NAMES, 3, o["sleep"].as<const char *>());
    if (i < 0) { err = "sleep must be battery, always or never"; return false; }
    s.sleep = i;
  }
  if (!o["offline_source"].isNull()) {
    int i = nameIndex(SOURCE_NAMES, 4, o["offline_source"].as<const char *>());
    if (i < 0) { err = "offline_source must be auto, clock, sd or wifi"; return false; }
    s.offlineSource = i;
  }
  if (!takeBool(o["clock"], s.clock, "clock", err)) return false;
  if (!takeInt(o["clock_full_every"], s.clockFullEvery, 1, 1440, "clock_full_every", err)) return false;
  if (!takeBool(o["local_buttons"], s.localButtons, "local_buttons", err)) return false;
  if (!takeBool(o["adaptive"], s.adaptive, "adaptive", err)) return false;
  if (!takeInt(o["partial_temp"], s.partialTemp, -1, 127, "partial_temp", err)) return false;
  if (!takeInt(o["full_temp"], s.fullTemp, -1, 127, "full_temp", err)) return false;
  if (!takeInt(o["panel_idle_ms"], s.panelIdleMs, 0, 60000, "panel_idle_ms", err)) return false;
  if (!takeInt(o["slide_s"], s.slideS, 10, 65535, "slide_s", err)) return false;
  if (!takeInt(o["clean_delay_s"], s.cleanDelayS, 0, 3600, "clean_delay_s", err)) return false;
  if (!takeInt(o["cpu_mhz"], s.cpuMhz, 80, 240, "cpu_mhz", err)) return false;
  if (s.cpuMhz != 80 && s.cpuMhz != 160 && s.cpuMhz != 240) { err = "cpu_mhz must be 80, 160 or 240"; return false; }
  if (!takeInt(o["sd_log_s"], s.sdLogS, 0, 65535, "sd_log_s", err)) return false;
  if (!takeStr(o["wifi_ssid"], s.wifiSsid, 32, "wifi_ssid", err)) return false;
  if (!takeStr(o["wifi_pass"], s.wifiPass, 64, "wifi_pass", err)) return false;
  if (!takeStr(o["trmnl_url"], s.trmnlUrl, 200, "trmnl_url", err)) return false;
  if (!takeStr(o["trmnl_key"], s.trmnlKey, 100, "trmnl_key", err)) return false;
  if (s.trmnlUrl.length() && !s.trmnlUrl.startsWith("http://")) {
    err = "trmnl_url must start with http:// (https is not supported on the device)";
    return false;
  }
  bool cpuChanged = s.cpuMhz != cfg.cpuMhz;
  cfg = s;
  settingsSave();
  if (cpuChanged) applyCpuClock();
  return true;
}

String settingsJson() {
  JsonDocument doc;
  doc["full_every"] = cfg.fullEvery;
  doc["offline_after_s"] = cfg.offlineAfterS;
  doc["utc_offset_min"] = cfg.utcOffsetMin;
  doc["temp_offset"] = cfg.tempOffset;
  doc["sleep"] = SLEEP_NAMES[cfg.sleep];
  doc["offline_source"] = SOURCE_NAMES[cfg.offlineSource];
  doc["clock"] = cfg.clock;
  doc["clock_full_every"] = cfg.clockFullEvery;
  doc["local_buttons"] = cfg.localButtons;
  doc["adaptive"] = cfg.adaptive;
  doc["partial_temp"] = cfg.partialTemp;
  doc["full_temp"] = cfg.fullTemp;
  doc["panel_idle_ms"] = cfg.panelIdleMs;
  doc["slide_s"] = cfg.slideS;
  doc["clean_delay_s"] = cfg.cleanDelayS;
  doc["cpu_mhz"] = cfg.cpuMhz;
  doc["sd_log_s"] = cfg.sdLogS;
  doc["wifi_ssid"] = cfg.wifiSsid;
  doc["wifi_pass_set"] = cfg.wifiPass.length() > 0;
  doc["trmnl_url"] = cfg.trmnlUrl;
  // A fingerprint, so the host can tell whether the key matches without reading it.
  char crc[9] = "";
  if (cfg.trmnlKey.length())
    snprintf(crc, sizeof(crc), "%08lx",
             (unsigned long)crc32Update(0, (const uint8_t *)cfg.trmnlKey.c_str(), cfg.trmnlKey.length()));
  doc["trmnl_key_crc"] = crc;
  String out;
  serializeJson(doc, out);
  return out;
}

// The APB clock stays at 80 MHz at all three settings, so UART, SPI and I2C
// timings do not change.
void applyCpuClock() { setCpuFrequencyMhz(cfg.cpuMhz); }
