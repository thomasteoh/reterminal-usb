// Framing over UART0 (CH340C, 1 Mbaud). Frames: A5 5A, type, seq, len u32, payload, crc32.
#include "app.h"
#include <stdarg.h>

#ifndef LINK_BAUD
#define LINK_BAUD 1000000
#endif
#ifndef TX_CHUNK
#define TX_CHUNK 32
#endif
#ifndef TX_GAP_US
#define TX_GAP_US 200
#endif

uint32_t crcErrors = 0;
static uint32_t crcTable[256];
static SemaphoreHandle_t txMutex;
static uint8_t *rxBuf = nullptr;

uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n) {
  crc = ~crc;
  while (n--) crc = crcTable[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

bool linkInit() {
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
    crcTable[i] = c;
  }
  txMutex = xSemaphoreCreateMutex();
  rxBuf = (uint8_t *)ps_malloc(MAX_PAYLOAD);
  Serial.setRxBufferSize(65536);
  Serial.begin(LINK_BAUD);
  return rxBuf != nullptr;
}

// The button task and the main loop both send: the mutex keeps frames whole.
void sendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint32_t len) {
  uint8_t hdr[8] = {0xA5, 0x5A, type, seq,
                    (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16), (uint8_t)(len >> 24)};
  uint32_t crc = crc32Update(0, hdr + 2, 6);
  crc = crc32Update(crc, payload, len);
  uint8_t tail[4] = {(uint8_t)crc, (uint8_t)(crc >> 8), (uint8_t)(crc >> 16), (uint8_t)(crc >> 24)};
  // Pace output in small chunks: the macOS CH340 driver drops bytes from long bursts.
  auto paced = [](const uint8_t *p, size_t n) {
    while (n) {
      size_t k = min<size_t>(n, TX_CHUNK);
      Serial.write(p, k);
      Serial.flush();
      delayMicroseconds(TX_GAP_US);
      p += k; n -= k;
    }
  };
  xSemaphoreTake(txMutex, portMAX_DELAY);
  paced(hdr, 8);
  if (len) paced(payload, len);
  paced(tail, 4);
  xSemaphoreGive(txMutex);
}

void sendAck(uint8_t seq, uint8_t status, const char *msg) {
  uint8_t buf[160];
  buf[0] = status;
  size_t n = 1;
  if (msg) { size_t m = strnlen(msg, sizeof(buf) - 1); memcpy(buf + 1, msg, m); n += m; }
  sendFrame(T_ACK, seq, buf, n);
}

void sendText(uint8_t type, uint8_t seq, const String &s) {
  sendFrame(type, seq, (const uint8_t *)s.c_str(), s.length());
}

void sendLog(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  sendFrame(T_LOG, 0, (const uint8_t *)buf, min<int>(max(n, 0), sizeof(buf) - 1));
}

// ---- Parser ---------------------------------------------------------------
static inline uint32_t rd32(const uint8_t *p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}
enum ParseState { S_SYNC1, S_SYNC2, S_HDR, S_PAYLOAD, S_CRC };
static ParseState state = S_SYNC1;
static uint8_t hdr[6], crcBytes[4];
static uint32_t pos = 0, plen = 0, lastByteMs = 0;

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
        uint32_t got = crc32Update(crc32Update(0, hdr, 6), rxBuf, plen);
        state = S_SYNC1;
        if (want != got) { crcErrors++; sendAck(hdr[1], ST_BAD_CRC); }
        else onFrame(hdr[0], hdr[1], rxBuf, plen);
      }
      break;
  }
}

void linkPoll() {
  // Bulk reads: one HAL call per byte is too slow at 1 Mbaud.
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
}

bool linkIdle() { return state == S_SYNC1 && Serial.available() == 0; }
