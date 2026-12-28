#pragma once
// Symulator czujników dla gołego ESP32 – generuje wiarygodne odczyty HX711, BNO055 i BMP280
// z ich własnymi częstotliwościami, więc testuje ten sam tor (uśrednianie, powtórzenia, ramki),
// którym pójdą prawdziwe dane. Włączany przez ROPESYNC_SIMULATE_SENSORS (platformio.ini).
//
// Scenariusz (powtarza się co 150 s, liczony od START sesji):
//   0–8 s stanie pod ścianą · 8–70 s wspinaczka ~9 m z wpinkami co 12 s · 70 s odpadnięcie
//   (0,7 s swobodnego spadku, szarpnięcie ~2,5 kN) · do 85 s wiszenie · opuszczanie · stanie.
#include "SensorSource.h"

class SimSensors : public SensorSource {
 public:
  static constexpr float COUNTS_PER_N = 42.0f;
  static constexpr int32_t TARE_RAW = 84213;

  void begin() override { restartScenario(0, 0); }
  bool simulated() const override { return true; }
  bool pollLoad(uint32_t nowMs, int32_t& raw) override;
  bool pollImu(uint32_t nowMs, ImuReading& out) override;
  bool pollBaro(uint32_t nowMs, BaroReading& out) override;
  float loadCountsPerN() const override { return COUNTS_PER_N; }

  // Scenariusz zaczyna się od originMs; odczyty są dostępne już od (originMs - primeMs),
  // żeby dało się "napełnić" historię do tary przed startem.
  void restartScenario(uint32_t originMs, uint32_t primeMs);

 private:
  struct World {
    float altM;        // wysokość względem podłoża
    float loadN;       // siła na linie
    float fUp;         // siła właściwa w pionie [m/s^2] (9.81 w spoczynku, ~0 w swobodnym spadku)
    float fx, fy;      // siła właściwa w poziomie [m/s^2]
  };
  World world(float t) const;
  void orientation(float t, float q[4]) const;
  float seconds(uint32_t ms) const { return static_cast<int32_t>(ms - origin_) / 1000.0f; }
  float noise(float sigma);
  static bool due(uint32_t now, uint32_t& next, uint32_t periodMs);

  uint32_t origin_ = 0;
  uint32_t nextLoad_ = 0, nextImu_ = 0, nextBaro_ = 0;
  uint32_t rng_ = 0x2545F491u;
};
