#pragma once
#include <stdint.h>
namespace Config {
constexpr int HX_DOUT=21, HX_SCK=22;
constexpr int IMU_SDA=25, IMU_SCL=26;
constexpr uint8_t BMP_ADDR=0x77, WIFI_CHANNEL=1;
constexpr unsigned long SAMPLE_INTERVAL_MS=100;
constexpr unsigned long ACK_TIMEOUT_MS=1500;
constexpr unsigned long BUTTON_DEBOUNCE_MS=40;
// WYPelnij wg PCB. -1 wyłącza dany element.
constexpr int START_BUTTON_PIN=27; // przycisk między GPIO a GND (INPUT_PULLUP)
constexpr int GREEN_LED_PIN=13;
constexpr int BLUE_LED_PIN=14;
constexpr bool GREEN_LED_ACTIVE_HIGH=true;
constexpr bool BLUE_LED_ACTIVE_HIGH=true;
// Czerwona LED zasilania jest sprzętowa: 3V3 -> rezystor -> LED -> GND.
}

