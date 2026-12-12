#pragma once
#include <HX711.h>
#include <stdint.h>
class LoadCell {
public:
  bool begin();
  bool tare();
  bool read(int32_t& rawDelta);
private:
  HX711 hx_;
  bool initialized_=false;
};
