#pragma once
#include <stdint.h>

// ============================================================================
//  SYMULACJA CZUJNIKÓW
//  1 = dane generowane (goły ESP32, bez czujników), 0 = prawdziwe czujniki.
//  Ustawiana przez środowisko w platformio.ini (esp32dev-sim / esp32dev) –
//  przed wysłaniem urządzenia z czujnikami wystarczy wgrać środowisko "esp32dev".
// ============================================================================
#ifndef ROPESYNC_SIMULATE_SENSORS
#define ROPESYNC_SIMULATE_SENSORS 0
#endif

namespace Config {
// --- Identyfikacja ---
constexpr const char* BLE_NAME = "RopeSync";
constexpr const char* FIRMWARE_VERSION = "2.0.0";  // symulator dopisuje przedrostek "sim-"

// ============================================================================
//  PINY – wg rozpiski złącz H1/H2/H3 urządzenia. -1 wyłącza dany element.
//  Po wgraniu sprawdź w Serial Monitor (115200) raport "[CZUJNIKI]" i "[I2C]".
// ============================================================================
// HX711 (złącze H2: "HX – SCK, DT")
constexpr int HX_SCK = 32;
constexpr int HX_DOUT = 33;            // DT; jeśli HX711 nie odpowiada, spróbuj 34
// BNO055 + BMP280 na wspólnej magistrali I2C (złącze H1: "IMU – SDA, SCL, RST")
constexpr int IMU_SDA = 21;
constexpr int IMU_SCL = 22;
constexpr int IMU_RST_PIN = 23;        // reset BNO055 (aktywny stanem niskim); -1 = niepodłączony
// Diody (złącze H1)
constexpr int LED_POWER_PIN = 17;      // LED1: urządzenie włączone (w trybie symulacji miga)
constexpr int LED_RECORDING_PIN = 18;  // LED2: trwa nagrywanie sesji (START z aplikacji)
constexpr int LED_LINK_PIN = 16;       // LED3: połączenie z aplikacją (BLE)
constexpr bool LED_ACTIVE_HIGH = true; // false, jeśli dioda świeci przy stanie niskim
// Przycisk (złącze H1, GPIO 19) – celowo NIEUŻYWANY: sesją steruje aplikacja
constexpr int START_BUTTON_PIN = 19;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 40;

// --- Czujniki ---
// BMP280: adres 0x76 albo 0x77 zależnie od pinu SDO – firmware próbuje obu, zaczynając od tego
constexpr uint8_t BMP_ADDR = 0x77;
constexpr uint32_t I2C_CLOCK_HZ = 50000;       // obniżone z uwagi na wcześniejsze NACK
// BNO055: false = tryb IMU (akcelerometr + żyroskop). Magnetometr przekłamują stalowe
// karabinki i ekspresy, a i tak nie trafia do ramki. true = NDOF (z magnetometrem).
constexpr bool BNO_USE_MAGNETOMETER = false;
constexpr uint32_t IMU_READ_INTERVAL_MS = 10;  // fuzja BNO055 daje do 100 Hz
constexpr uint32_t BARO_READ_INTERVAL_MS = 40; // BMP280 ustawiony na ok. 26 Hz
// HX711: 10 SPS (pin RATE do GND) albo 80 SPS (RATE do VCC). Odczyt i tak idzie, gdy HX
// zgłosi gotowość – ta wartość jest informacyjna i ustawia tempo w symulatorze.
constexpr uint32_t HX_RATE_SPS = 10;
// Skala tensometru: ile jednostek surowych HX711 na 1 N. 0 = nieskalibrowany
// (aplikacja zapisze surowe load_raw, a force_n zostawi puste).
constexpr float LOAD_COUNTS_PER_N = 0.0f;

// --- Strumień danych ---
constexpr uint32_t DEFAULT_RATE_HZ = 20;
constexpr uint32_t MIN_RATE_HZ = 10;
constexpr uint32_t MAX_RATE_HZ = 50;
constexpr uint8_t SAMPLES_PER_FRAME = 2;       // na żywo: 2 próbki = ramka 78 B, 10 ramek/s przy 20 Hz
constexpr uint8_t SYNC_SAMPLES_PER_FRAME = 4;  // SYNC: ramka 152 B (mieści się w MTU iOS 185)
constexpr uint32_t SYNC_RECORDS = 6000;        // symulowana pamięć: 5 min przy 20 Hz
constexpr uint32_t SYNC_FRAME_DELAY_MS = 8;
}  // namespace Config
