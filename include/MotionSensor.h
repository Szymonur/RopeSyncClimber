#pragma once
#include <Adafruit_BNO055.h>
#include <Adafruit_BMP280.h>
#include <Wire.h>
#include "SampleAggregator.h"
// BNO055 (przyspieszenie, prędkość kątowa, kwaternion z fuzji) i BMP280 (ciśnienie, temperatura)
// na wspólnej magistrali I2C. Orientację względną liczy SampleAggregator.
class MotionSensor {
 public:
  void begin();
  bool readImu(ImuReading& out);
  bool readBaro(BaroReading& out);
  bool imuReady() const { return bnoReady_; }
  bool baroReady() const { return bmpReady_; }
  uint8_t baroAddress() const { return bmpAddr_; }
  // Ponowna inicjalizacja BMP280, gdy nie odpowiedział przy starcie (BNO055 tylko przy starcie)
  void retryMissing();
 private:
  bool beginImu();
  bool beginBaro();
  void scanI2c();
  uint8_t bmpAddr_ = 0;
  Adafruit_BNO055 bno_{55, 0x28, &Wire};
  Adafruit_BMP280 bmp_{&Wire};
  bool bnoReady_ = false, bmpReady_ = false;
};
