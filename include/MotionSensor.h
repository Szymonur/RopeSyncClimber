#pragma once
#include <Adafruit_BNO055.h>
#include <Adafruit_BMP280.h>
#include <Wire.h>
#include "SensorPacket.h"
class MotionSensor {
public:
  bool begin();
  bool zeroOrientation(); // punkt odniesienia, nie kalibracja fabryczna
  void read(SensorPacket& packet);
private:
  Adafruit_BNO055 bno_{55,0x28,&Wire};
  Adafruit_BMP280 bmp_{&Wire};
  bool bnoReady_=false, bmpReady_=false, referenceReady_=false;
  float refW_=1,refX_=0,refY_=0,refZ_=0;
};
