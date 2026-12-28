#pragma once
// Prawdziwe czujniki: HX711 + BNO055 + BMP280.
#include "SensorSource.h"
#include "LoadCell.h"
#include "MotionSensor.h"

class RealSensors : public SensorSource {
 public:
  void begin() override;
  bool simulated() const override { return false; }
  bool pollLoad(uint32_t nowMs, int32_t& raw) override;
  bool pollImu(uint32_t nowMs, ImuReading& out) override;
  bool pollBaro(uint32_t nowMs, BaroReading& out) override;
  float loadCountsPerN() const override;

 private:
  LoadCell load_;
  MotionSensor motion_;
  uint32_t nextImu_ = 0, nextBaro_ = 0, nextRetry_ = 0;
};
