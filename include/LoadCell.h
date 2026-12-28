#pragma once
#include <HX711.h>
#include <stdint.h>
// HX711: surowe odczyty bez tary. Tarę wyznacza SampleAggregator i wysyła raz w komunikacie CAL,
// dzięki czemu po zmianie kalibracji da się przeliczyć stare dane.
class LoadCell {
 public:
  bool begin();
  bool read(int32_t& raw);  // nieblokujące: true tylko, gdy HX711 ma nowy pomiar
 private:
  HX711 hx_;
  bool initialized_ = false;
};
