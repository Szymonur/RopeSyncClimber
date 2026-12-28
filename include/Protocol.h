#pragma once
// RopeSync – protokół BLE v2 (ESP32 -> aplikacja). Musi zgadzać się z lib/ble/protocol.ts w aplikacji.
// Ten plik nie zależy od Arduino, więc kompiluje się też na komputerze (test/host).
//
// Jedna charakterystyka BLE: ESP wysyła NOTIFY, telefon pisze komendy tekstowe.
//
// RAMKA BINARNA (pierwszy bajt < 0x20), little-endian:
//   [0] typ: 0x01 dane na żywo, 0x02 dane z synchronizacji (SYNC)
//   [1] wersja protokołu (2)
//   [2] liczba próbek w ramce (1..MAX_SAMPLES_PER_FRAME)
//   [3] znacznik sesji (zmienia się przy START/STOP)
//   [4..] próbki po 37 B (WireSample niżej)
//
// PRÓBKA (37 B) – 20 razy na sekundę. Szybsze czujniki są uśredniane w oknie 50 ms,
// wolniejsze (HX711 10 SPS) powtarzają ostatnią wartość z wyzerowanym bitem *_FRESH.
//   uint32 seq          numer próbki od startu sesji (luka = zgubiona próbka)
//   uint32 t_ms         czas ESP od startu sesji [ms] (koniec okna uśredniania)
//   uint8  status       bity StatusBits
//   int32  load_raw     surowy odczyt HX711 (BEZ tary; tara i skala w komunikacie CAL)
//   int16  ax, ay, az   przyspieszenie z grawitacją, układ czujnika      [0.01 m/s^2]
//   int16  gx, gy, gz   prędkość kątowa, układ czujnika                  [1/16 deg/s]
//   int16  qw,qx,qy,qz  orientacja WZGLĘDEM odniesienia z CAL (jednostk.) [1/16384]
//   float  pressure_pa  ciśnienie [Pa]; wysokość względna = f(pressure, p0 z CAL)
// Skale int16 to natywne jednostki BNO055 – bez utraty dokładności względem czujnika.
//
// KOMUNIKATY TEKSTOWE ESP -> telefon:
//   ACK:START:<znacznik>:<Hz>:<firmware>
//   ACK:STOP:<znacznik>:<wysłane próbki>:<przepełnienia>
//   ACK:RATE:<Hz>      ACK:TARE
//   INFO:<wersja protokołu>:<Hz>:<firmware>           (odpowiedź na INFO)
//   CAL:<znacznik>:<t_ms>:<load_tare_raw>:<load_counts_per_n>:<p0_pa>:<ref_qw>:<ref_qx>:<ref_qy>:<ref_qz>:<temp_c>
//        punkt odniesienia obowiązujący od t_ms; pole puste = nieznane.
//        Wysyłany po ACK:START, po ACK:TARE, po INFO i przed danymi SYNC.
//   META:<liczba rekordów>   END                      (tryb SYNC)
//
// KOMENDY telefon -> ESP: START, STOP, TARE, RATE:<Hz>, SYNC, INFO

#include <stdint.h>
#include <stddef.h>

namespace Proto {

constexpr uint8_t VERSION = 2;
constexpr uint8_t FRAME_LIVE = 0x01;
constexpr uint8_t FRAME_SYNC = 0x02;
constexpr size_t HEADER_SIZE = 4;
constexpr size_t SAMPLE_SIZE = 37;
// 4 + 6 * 37 = 226 B (MTU >= 229). Domyślnie wysyłamy po 2 (ramka 78 B, MTU >= 81),
// czyli 10 powiadomień/s przy 20 Hz i ok. 100 ms opóźnienia podglądu.
constexpr uint8_t MAX_SAMPLES_PER_FRAME = 6;

// Skale wartości całkowitych (natywne jednostki BNO055)
constexpr float ACCEL_LSB_PER_MS2 = 100.0f;  // 1 LSB = 0.01 m/s^2
constexpr float GYRO_LSB_PER_DPS = 16.0f;    // 1 LSB = 1/16 deg/s
constexpr float QUAT_LSB = 16384.0f;         // 1 LSB = 1/16384

namespace StatusBits {
constexpr uint8_t LOAD_OK = 1u << 0;     // tensometr działa (wartość load_raw ważna)
constexpr uint8_t IMU_OK = 1u << 1;      // BNO055 działa (ax..qz ważne)
constexpr uint8_t BARO_OK = 1u << 2;     // BMP280 działa (pressure_pa ważne)
constexpr uint8_t LOAD_FRESH = 1u << 3;  // w tym oknie przyszedł nowy odczyt HX711 (0 = powtórzony)
constexpr uint8_t IMU_FRESH = 1u << 4;   // nowy odczyt IMU w oknie
constexpr uint8_t BARO_FRESH = 1u << 5;  // nowy odczyt barometru w oknie
constexpr uint8_t REF_OK = 1u << 6;      // kwaternion jest względny (jest odniesienie z CAL)
constexpr uint8_t SIMULATED = 1u << 7;   // dane wygenerowane przez symulator, NIE z czujników
}  // namespace StatusBits

#pragma pack(push, 1)
struct WireSample {
  uint32_t seq;
  uint32_t t_ms;
  uint8_t status;
  int32_t load_raw;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  int16_t qw, qx, qy, qz;
  float pressure_pa;
};
struct FrameHeader {
  uint8_t type;
  uint8_t version;
  uint8_t count;
  uint8_t session;
};
#pragma pack(pop)

static_assert(sizeof(WireSample) == SAMPLE_SIZE, "WireSample musi mieć 37 B – aplikacja parsuje ten układ");
static_assert(sizeof(FrameHeader) == HEADER_SIZE, "Nagłówek musi mieć 4 B");

constexpr size_t frameSize(uint8_t count) { return HEADER_SIZE + count * SAMPLE_SIZE; }

// Zaokrąglenie z nasyceniem do int16 (wartość spoza zakresu nie "przewinie się" na przeciwny znak)
inline int16_t toI16(float value, float lsb) {
  float v = value * lsb;
  if (!(v == v)) return 0;  // NaN
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return static_cast<int16_t>(v < 0 ? v - 0.5f : v + 0.5f);
}

}  // namespace Proto
