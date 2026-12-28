#include "StatusLed.h"
#include "Config.h"
#include <Arduino.h>

static void setupLed(int pin) {
  if (pin >= 0) pinMode(pin, OUTPUT);
}

static void setLed(int pin, bool on) {
  if (pin < 0) return;
  digitalWrite(pin, (on == Config::LED_ACTIVE_HIGH) ? HIGH : LOW);
}

void StatusLed::begin() {
  setupLed(Config::LED_POWER_PIN);
  setupLed(Config::LED_RECORDING_PIN);
  setupLed(Config::LED_LINK_PIN);
  update(false, false, false);
}

void StatusLed::update(bool simulated, bool connected, bool recording) {
  bool blink = (millis() / 500) % 2 == 0;
  // LED1: urządzenie działa; w symulacji miga – od razu widać, że to nie prawdziwe dane
  setLed(Config::LED_POWER_PIN, simulated ? blink : true);
  // LED2: nagrywanie sesji (od START do STOP z aplikacji)
  setLed(Config::LED_RECORDING_PIN, recording);
  // LED3: telefon połączony
  setLed(Config::LED_LINK_PIN, connected);
}
