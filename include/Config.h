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

namespace Config
{
    // --- Identyfikacja ---
    // Maks. 5 znaków: razem z "sim-" musi zmieścić się w 10 B pakietu (LinkPacket.h)
    constexpr const char *FIRMWARE_VERSION = "4.0.0"; // symulator dopisuje przedrostek "sim-"

    // ============================================================================
    //  PINY – wg rozpiski złącz H1/H2/H3 urządzenia. -1 wyłącza dany element.
    //  Po wgraniu sprawdź w Serial Monitor (115200) raport "[CZUJNIKI]" i "[I2C]".
    // ============================================================================
    // HX711 (złącze H2: "HX – SCK, DT")
    constexpr int HX_SCK = 33;
    constexpr int HX_DOUT = 34; // DT (GPIO 34 jest tylko wejściem – wystarcza)
    // BNO055 + BMP280 na wspólnej magistrali I2C (złącze H1: "IMU – SDA, SCL, RST")
    constexpr int IMU_SDA = 22;
    constexpr int IMU_SCL = 23;
    constexpr int IMU_RST_PIN = 25; // reset BNO055 (aktywny stanem niskim); -1 = niepodłączony
    // Diody (złącze H1)
    constexpr int LED_POWER_PIN = 18;      // LED1: urządzenie włączone (w trybie symulacji miga)
    constexpr int LED_RECORDING_PIN = 17;  // LED2: trwa sesja; miga podczas tarowania po wciśnięciu przycisku
    constexpr int LED_LINK_PIN = 16;       // LED3: łączność z urządzeniem asekurującego (ESP-NOW)
    constexpr bool LED_ACTIVE_HIGH = true; // false, jeśli dioda świeci przy stanie niskim
    // Przycisk start/stop między GPIO a GND (INPUT_PULLUP). Działa równorzędnie z aplikacją.
    constexpr int START_BUTTON_PIN = 21;
    constexpr unsigned long BUTTON_DEBOUNCE_MS = 40;
    // Tyle trzeba przytrzymać przycisk, żeby zacząć albo zakończyć sesję (ochrona przed przypadkiem)
    constexpr uint32_t BUTTON_HOLD_MS = 5000;
    // Trzymanie przycisku porusza urządzeniem, więc tara jest liczona tyle czasu po jego puszczeniu
    constexpr uint32_t BUTTON_TARE_DELAY_MS = 3000;

    // --- Radio ESP-NOW (kanał i sieć: LinkPacket.h) ---
    // Ile poprzednich próbek powtarza każdy pakiet. 2 = zgubienie dwóch pakietów z rzędu niczego nie
    // psuje. 0 = tylko bieżąca, najwyżej 4. Nie dodaje opóźnienia.
    constexpr uint8_t SAMPLE_COPIES = 2;
    constexpr uint32_t LINK_TIMEOUT_MS = 1500; // tyle bez sygnału asekurującego = brak łączności
    // Nieużywany moduł nRF24: te dwa piny trzymają go w uśpieniu. -1, jeśli modułu już nie ma.
    constexpr int NRF_CE = 5;
    constexpr int NRF_CSN = 15;

    // --- Czujniki ---
    // BMP280: adres 0x76 albo 0x77 zależnie od pinu SDO – firmware próbuje obu, zaczynając od tego
    constexpr uint8_t BMP_ADDR = 0x77;
    constexpr uint32_t I2C_CLOCK_HZ = 50000; // obniżone z uwagi na wcześniejsze NACK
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
    constexpr float LOAD_COUNTS_PER_N = 445.16017f;

    // --- Strumień danych ---
    // Model na urządzeniu asekurującego był uczony na 20 Hz – nie zmieniaj bez nowego modelu
    constexpr uint32_t SAMPLE_RATE_HZ = 20;
} // namespace Config
