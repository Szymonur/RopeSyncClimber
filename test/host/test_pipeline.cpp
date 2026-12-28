// Test na komputerze (bez ESP32): symulator -> agregator -> próbki protokołu v2.
//   g++ -std=c++17 -O2 -Iinclude -Itest/host/stub test/host/test_pipeline.cpp src/SimSensors.cpp -o /tmp/rs_test && /tmp/rs_test /tmp/frames.bin
// Sprawdza wartości fizyczne po przeliczeniu z jednostek protokołu i zapisuje ramki
// (oraz linię CAL) do pliku, który parsuje test aplikacji (protocol.ts).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "Protocol.h"
#include "SampleAggregator.h"
#include "SensorSource.h"
#include "SimSensors.h"

static int failures = 0;
#define CHECK(cond, ...)                         \
  do {                                           \
    if (!(cond)) {                               \
      failures++;                                \
      std::printf("FAIL %s:%d ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);                  \
      std::printf("\n");                         \
    }                                            \
  } while (0)

int main(int argc, char** argv) {
  using namespace Proto;
  SimSensors sim;
  SampleAggregator agg(true);
  const uint32_t period = 50;

  // Jak captureFullReference() w main.cpp
  const uint32_t start = 123456;
  sim.restartScenario(start, 1000);
  for (uint32_t t = start - 1000; static_cast<int32_t>(start - t) >= 0; t += 5) pollSensors(sim, agg, t);
  agg.resetWindow();
  agg.captureReference(start, true, true, true);
  const Reference ref = agg.reference();
  CHECK(ref.loadValid && ref.pressureValid && ref.quatValid && ref.tempValid, "odniesienie niepełne");
  CHECK(std::fabs(ref.loadTareRaw - (SimSensors::TARE_RAW + 5 * SimSensors::COUNTS_PER_N)) < 60,
        "tara %d", ref.loadTareRaw);

  std::vector<WireSample> samples;
  uint32_t seq = 0, next = start + period;
  for (uint32_t now = start; now < start + 150000; now++) {  // pełny cykl scenariusza, krok 1 ms
    pollSensors(sim, agg, now);
    if (static_cast<int32_t>(now - next) >= 0) {
      next += period;
      WireSample s;
      agg.emit(now, s);
      s.seq = seq++;
      s.t_ms = now - start;
      samples.push_back(s);
    }
  }
  CHECK(samples.size() == 2999 || samples.size() == 3000, "liczba próbek %zu", samples.size());

  int loadFresh = 0;
  double maxForce = 0, maxAlt = -1e9, minAccNorm = 1e9;
  uint32_t maxForceT = 0;
  for (size_t i = 0; i < samples.size(); i++) {
    const WireSample& s = samples[i];
    uint8_t all = StatusBits::LOAD_OK | StatusBits::IMU_OK | StatusBits::BARO_OK | StatusBits::REF_OK |
                  StatusBits::SIMULATED | StatusBits::IMU_FRESH | StatusBits::BARO_FRESH;
    if ((s.status & all) != all) { CHECK(false, "status 0x%02X przy seq %u", s.status, s.seq); break; }
    if (s.status & StatusBits::LOAD_FRESH) loadFresh++;
    double force = (s.load_raw - ref.loadTareRaw) / SimSensors::COUNTS_PER_N;
    if (force > maxForce) { maxForce = force; maxForceT = s.t_ms; }
    double alt = 44330.0 * (1.0 - std::pow(s.pressure_pa / ref.p0Pa, 1.0 / 5.255));
    if (alt > maxAlt) maxAlt = alt;
    double ax = s.ax / ACCEL_LSB_PER_MS2, ay = s.ay / ACCEL_LSB_PER_MS2, az = s.az / ACCEL_LSB_PER_MS2;
    double an = std::sqrt(ax * ax + ay * ay + az * az);
    if (an < minAccNorm) minAccNorm = an;
    double qn = std::sqrt(double(s.qw) * s.qw + double(s.qx) * s.qx + double(s.qy) * s.qy + double(s.qz) * s.qz) / QUAT_LSB;
    if (std::fabs(qn - 1.0) > 0.001) { CHECK(false, "kwaternion nie jest jednostkowy %f", qn); break; }
  }
  const WireSample& first = samples[0];
  // Pierwsza próbka po starcie: HX711 jeszcze bez nowego odczytu -> powtórzona wartość z historii, nie 0
  CHECK(std::fabs((first.load_raw - ref.loadTareRaw) / SimSensors::COUNTS_PER_N) < 5, "siła w 1. próbce %d", first.load_raw);
  // HX711 10 SPS przy 20 Hz: co druga próbka świeża, reszta to powtórzenie
  CHECK(loadFresh > 1400 && loadFresh < 1600, "świeże odczyty HX711: %d", loadFresh);
  CHECK(std::fabs(first.qw / QUAT_LSB - 1.0) < 0.01, "orientacja względna na starcie qw=%f", first.qw / QUAT_LSB);
  CHECK(std::fabs(first.az / ACCEL_LSB_PER_MS2 - 9.81) < 0.6, "az na starcie %f", first.az / ACCEL_LSB_PER_MS2);
  CHECK(maxForce > 2000 && maxForce < 2700, "szczyt siły %f N", maxForce);
  CHECK(maxForceT > 70500 && maxForceT < 71200, "czas szczytu %u ms", maxForceT);
  CHECK(maxAlt > 8.5 && maxAlt < 10.5, "najwyższy punkt %f m", maxAlt);
  CHECK(minAccNorm < 1.5, "brak swobodnego spadku (min |a| = %f)", minAccNorm);

  std::printf("próbek: %zu, świeże HX711: %d, szczyt siły: %.0f N w %u ms, max wysokość: %.2f m, min |a|: %.2f\n",
              samples.size(), loadFresh, maxForce, maxForceT, maxAlt, minAccNorm);

  // Brak czujnika: po upływie limitu bity OK znikają, a wartości są zerowane
  {
    SampleAggregator a2(false);
    a2.addLoad(0, 1000);
    WireSample s;
    a2.emit(50, s);
    CHECK((s.status & StatusBits::LOAD_OK) && (s.status & StatusBits::LOAD_FRESH) && s.load_raw == 1000, "HX świeży");
    a2.emit(100, s);
    CHECK((s.status & StatusBits::LOAD_OK) && !(s.status & StatusBits::LOAD_FRESH) && s.load_raw == 1000, "HX powtórzony");
    a2.emit(700, s);
    CHECK(!(s.status & StatusBits::LOAD_OK) && s.load_raw == 0, "HX po limicie");
    CHECK(!(s.status & (StatusBits::IMU_OK | StatusBits::BARO_OK | StatusBits::SIMULATED)), "brak IMU/BARO");
    // Uśrednianie: 4 odczyty w oknie -> średnia
    a2.addLoad(710, 10); a2.addLoad(720, 20); a2.addLoad(730, 30); a2.addLoad(740, 41);
    a2.emit(750, s);
    CHECK(s.load_raw == 25, "średnia HX %d", s.load_raw);
    CHECK(toI16(400.0f, ACCEL_LSB_PER_MS2) == 32767 && toI16(-400.0f, ACCEL_LSB_PER_MS2) == -32768, "nasycenie int16");
  }

  // Ramki dla testu aplikacji: [uint16 długość][bajty] ..., pierwsza pozycja to linia CAL
  if (argc > 1) {
    FILE* f = std::fopen(argv[1], "wb");
    char cal[256];
    std::snprintf(cal, sizeof(cal), "CAL:7:0:%d:%.4f:%.2f:%.6f:%.6f:%.6f:%.6f:%.2f", ref.loadTareRaw,
                  SimSensors::COUNTS_PER_N, ref.p0Pa, ref.qw, ref.qx, ref.qy, ref.qz, ref.tempC);
    uint16_t len = static_cast<uint16_t>(std::strlen(cal));
    std::fwrite(&len, 2, 1, f);
    std::fwrite(cal, 1, len, f);
    for (size_t i = 0; i + 1 < samples.size(); i += 2) {
      uint8_t frame[frameSize(2)];
      FrameHeader h = {FRAME_LIVE, VERSION, 2, 7};
      std::memcpy(frame, &h, sizeof(h));
      std::memcpy(frame + HEADER_SIZE, &samples[i], SAMPLE_SIZE);
      std::memcpy(frame + HEADER_SIZE + SAMPLE_SIZE, &samples[i + 1], SAMPLE_SIZE);
      len = sizeof(frame);
      std::fwrite(&len, 2, 1, f);
      std::fwrite(frame, 1, len, f);
    }
    std::fclose(f);
  }

  std::printf(failures ? "WYNIK: %d błędów\n" : "WYNIK: OK\n", failures);
  return failures ? 1 : 0;
}
