// UC8179 driver for the GDEY075T7 panel (800x480), black-and-white and 4 grey.
//
// Replaces GxEPD2_4G's GxEPD2_750_GDEY075T7. Command sequences, register
// values and the grey LUTs are taken from that driver (Jean-Marc Zingg,
// https://github.com/ZinggJM/GxEPD2_4G, GPL-3.0). What differs:
//  - no clear-screen full refresh before the first draw after a reset
//  - the controller is set up once per mode, not before every buffer write
//    and every full refresh
//  - no white filler written when switching between grey and black-and-white
//    (we always write both whole buffers then)
//  - SPI writes go out in blocks, not one byte per call
//  - grey pixels convert through a lookup table
//  - the busy wait sleeps 1 ms per poll and runs the caller's callback
#pragma once

#include <Arduino.h>
#include <SPI.h>

class Uc8179 {
 public:
  static const int W = 800, H = 480;

  Uc8179(int cs, int dc, int rst, int busy) : cs_(cs), dc_(dc), rst_(rst), busy_(busy) {}
  void begin(SPIClass &spi, uint32_t hz);
  void setBusyCallback(void (*cb)()) { busyCb_ = cb; }

  // fb: 1bpp, MSB first, bit set = black, W/8 bytes per row.
  // Waveform temperature t: > 0 forces that temperature (selects an OTP
  // waveform), < 0 uses the controller's own sensor.
  void full(const uint8_t *fb, int16_t t);
  // Writes the region and refreshes. Does a full refresh instead (with
  // fullT) and returns false when the controller has no black-and-white base
  // image for a differential update (after a reset or a grey refresh).
  bool partial(const uint8_t *fb, int x, int y, int w, int h, int16_t t, int16_t fullT);
  // Full-waveform refresh of one rectangle only (x, w multiples of 8): the
  // rest of the panel is not driven. Falls back to full() like partial().
  bool fullArea(const uint8_t *fb, int x, int y, int w, int h, int16_t t);
  // Grey refresh of one rectangle of a full-screen grey buffer (x, w multiples
  // of 8). The rest of the panel is not driven.
  void greyArea(const uint8_t *grey, int x, int y, int w, int h);
  // grey: 2bpp, MSB first, 0 black .. 3 white, W/4 bytes per row. Full screen.
  void grey(const uint8_t *grey);
  // The panel already shows fb (e.g. after deep sleep): load it as the base
  // for partial refreshes without refreshing.
  void assumeShown(const uint8_t *fb);

  void powerOff();
  void hibernate();  // controller deep sleep; needs a reset (begin) to wake
  bool powered() const { return powered_; }

 private:
  enum Mode : uint8_t { M_NONE, M_BW, M_GREY };

  void reset();
  void cmd(uint8_t c);
  void data(uint8_t d);
  void cmdData(uint8_t c, const uint8_t *d, size_t n);
  void waitBusy(const char *what, uint32_t timeoutMs);
  void initCommon();
  void ensureBw();
  void ensureGrey();
  void selectWaveform(int16_t t);
  void powerOn();
  void setArea(int x, int y, int w, int h);
  void writeGrey(const uint8_t *g, int x, int y, int w, int h);
  void writeBw(uint8_t command, const uint8_t *fb, int x, int y, int w, int h);
  void update(const char *what, uint32_t timeoutMs);

  int cs_, dc_, rst_, busy_;
  SPIClass *spi_ = nullptr;
  SPISettings settings_;
  void (*busyCb_)() = nullptr;
  Mode mode_ = M_NONE;
  bool powered_ = false;
  bool hibernating_ = false;
  bool bwBase_ = false;  // controller's old buffer holds what the panel shows (1bpp)
};
