// Buttons: polled in their own task, which also sends the events, so a press
// reaches the host even while the main loop waits for a panel refresh.
//
// Gestures per key: SHORT on release (< 1 s), DOUBLE instead of the second
// SHORT within 400 ms, HOLD once at 1 s while still down, REPEAT every 300 ms
// after that, LONG on release after >= 1 s. Two or more keys down together
// make a COMBO (key = bitmask), sent when all are released; the keys'
// own events are suppressed.
#include "app.h"

static const int PINS[3] = {PIN_KEY_GREEN, PIN_KEY_MIDDLE, PIN_KEY_LEFT};
static const uint32_t DEBOUNCE_MS = 30, HOLD_MS = 1000, REPEAT_MS = 300, DOUBLE_MS = 400;

volatile bool localFullRefresh = false;
static QueueHandle_t localQueue;

static void emit(uint8_t key, uint8_t kind, uint32_t ms) {
  ButtonEvent e{key, kind, (uint16_t)min<uint32_t>(ms, 65535)};
  uint8_t p[4] = {e.key, e.kind, (uint8_t)e.ms, (uint8_t)(e.ms >> 8)};
  sendFrame(T_EVENT_BUTTON, 0, p, 4);
  if (kind != BTN_REPEAT && kind != BTN_HOLD) xQueueSend(localQueue, &e, 0);
  // Green + left together: clear ghosting without the host.
  if (kind == BTN_COMBO && e.key == ((1 << KEY_GREEN) | (1 << KEY_LEFT)) && cfg.localButtons)
    localFullRefresh = true;
}

static void buttonTask(void *) {
  bool down[3] = {}, holdSent[3] = {};
  uint32_t since[3] = {}, lastRepeat[3] = {};
  uint8_t comboMask = 0;
  uint32_t comboHeld = 0;
  int lastShortKey = -1;
  uint32_t lastShortAt = 0;
  for (;;) {
    uint32_t now = millis();
    uint8_t mask = 0;
    for (int i = 0; i < 3; i++) {
      bool pressed = digitalRead(PINS[i]) == LOW;
      if (pressed && !down[i]) { down[i] = true; since[i] = now; holdSent[i] = false; }
      if (pressed) mask |= 1 << i;
    }
    if (__builtin_popcount(mask) >= 2) comboMask |= mask;

    for (int i = 0; i < 3; i++) {
      bool pressed = mask & (1 << i);
      uint32_t held = now - since[i];
      if (pressed) {
        if (comboMask) continue;
        if (!holdSent[i] && held >= HOLD_MS) { emit(i, BTN_HOLD, held); holdSent[i] = true; lastRepeat[i] = now; }
        else if (holdSent[i] && now - lastRepeat[i] >= REPEAT_MS) { emit(i, BTN_REPEAT, held); lastRepeat[i] = now; }
      } else if (down[i]) {
        down[i] = false;
        if (comboMask) { comboHeld = max(comboHeld, held); continue; }
        if (held < DEBOUNCE_MS) continue;
        if (held >= HOLD_MS) emit(i, BTN_LONG, held);
        else if (lastShortKey == i && now - lastShortAt <= DOUBLE_MS) { emit(i, BTN_DOUBLE, held); lastShortKey = -1; }
        else { emit(i, BTN_SHORT, held); lastShortKey = i; lastShortAt = now; }
      }
    }
    if (comboMask && mask == 0) {
      emit(comboMask, BTN_COMBO, comboHeld);
      comboMask = 0;
      comboHeld = 0;
      lastShortKey = -1;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void buttonsInit() {
  for (int p : PINS) pinMode(p, INPUT_PULLUP);
  localQueue = xQueueCreate(16, sizeof(ButtonEvent));
  // Stack: sendFrame + emit locals; 3 KB leaves headroom.
  xTaskCreatePinnedToCore(buttonTask, "buttons", 3072, nullptr, 2, nullptr, 0);
}

bool buttonPoll(ButtonEvent &e) { return xQueueReceive(localQueue, &e, 0) == pdTRUE; }
