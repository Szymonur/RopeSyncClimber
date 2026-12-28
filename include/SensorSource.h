#pragma once
// Wspólny interfejs źródła odczytów: prawdziwe czujniki (RealSensors) albo symulator (SimSensors).
// Reszta firmware nie wie, skąd pochodzą dane – podmiana nie zmienia formatu ramek.
#include <stdint.h>
#include "SampleAggregator.h"

class SensorSource {
 public:
  virtual ~SensorSource() {}
  virtual void begin() = 0;
  virtual bool simulated() const = 0;
  // Każda funkcja zwraca true, gdy jest NOWY odczyt (czujnik sam decyduje o swoim tempie)
  virtual bool pollLoad(uint32_t nowMs, int32_t& raw) = 0;
  virtual bool pollImu(uint32_t nowMs, ImuReading& out) = 0;
  virtual bool pollBaro(uint32_t nowMs, BaroReading& out) = 0;
  // Skala tensometru [jednostki surowe / N]; 0 = brak kalibracji
  virtual float loadCountsPerN() const = 0;
};

// Wszystkie nowe odczyty z danej chwili trafiają do agregatora
inline void pollSensors(SensorSource& src, SampleAggregator& agg, uint32_t nowMs) {
  int32_t raw;
  if (src.pollLoad(nowMs, raw)) agg.addLoad(nowMs, raw);
  ImuReading imu;
  if (src.pollImu(nowMs, imu)) agg.addImu(nowMs, imu);
  BaroReading baro;
  if (src.pollBaro(nowMs, baro)) agg.addBaro(nowMs, baro);
}
