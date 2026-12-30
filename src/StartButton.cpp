#include "StartButton.h"
#include <Arduino.h>
#include "Config.h"

void StartButton::begin() {
  if (Config::START_BUTTON_PIN >= 0) pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
}

void StartButton::update(uint32_t nowMs) {
  pressedNow_ = heldNow_ = false;
  if (Config::START_BUTTON_PIN < 0) return;
  const bool read = digitalRead(Config::START_BUTTON_PIN) == LOW;
  if (read != lastRead_) changedMs_ = nowMs;
  lastRead_ = read;
  if (read != down_ && nowMs - changedMs_ >= Config::BUTTON_DEBOUNCE_MS) {
    down_ = read;
    fired_ = false;
    pressedNow_ = down_;
    downSinceMs_ = nowMs;
  }
  if (down_ && !fired_ && nowMs - downSinceMs_ >= Config::BUTTON_HOLD_MS) {
    fired_ = true;
    heldNow_ = true;
  }
}
