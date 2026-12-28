#include "MotionSensor.h"
#include "Config.h"
#include <math.h>

void MotionSensor::begin() {
  if (Config::IMU_RST_PIN >= 0) {
    // Reset BNO055 przy starcie (pomaga, gdy czujnik "zawiesił się" po poprzednim uruchomieniu)
    pinMode(Config::IMU_RST_PIN, OUTPUT);
    digitalWrite(Config::IMU_RST_PIN, LOW);
    delay(10);
    digitalWrite(Config::IMU_RST_PIN, HIGH);
    delay(700);  // BNO055 potrzebuje ok. 650 ms na start po resecie
  }
  Wire.begin(Config::IMU_SDA, Config::IMU_SCL);
  Wire.setClock(Config::I2C_CLOCK_HZ);
  scanI2c();
  bnoReady_ = beginImu();
  bmpReady_ = beginBaro();
}

// Lista urządzeń na magistrali – szybka diagnoza okablowania
// (BNO055: 0x28 lub 0x29, BMP280: 0x76 lub 0x77)
void MotionSensor::scanI2c() {
  Serial.printf("[I2C] SDA=%d SCL=%d, znalezione adresy:", Config::IMU_SDA, Config::IMU_SCL);
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      found++;
    }
  }
  Serial.println(found ? "" : " BRAK (sprawdź piny SDA/SCL i zasilanie czujników)");
}

bool MotionSensor::beginImu() {
  adafruit_bno055_opmode_t mode =
      Config::BNO_USE_MAGNETOMETER ? OPERATION_MODE_NDOF : OPERATION_MODE_IMUPLUS;
  if (!bno_.begin(mode)) return false;
  bno_.setExtCrystalUse(true);
  return true;
}

bool MotionSensor::beginBaro() {
  // Adres zależy od pinu SDO modułu – najpierw ustawiony, potem drugi
  const uint8_t other = Config::BMP_ADDR == 0x77 ? 0x76 : 0x77;
  if (bmp_.begin(Config::BMP_ADDR, 0x58)) bmpAddr_ = Config::BMP_ADDR;
  else if (bmp_.begin(other, 0x58)) bmpAddr_ = other;
  else return false;
  // Ciśnienie x8 + filtr x4, odczyt ciągły: ok. 26 Hz, szum ok. 0,1 m wysokości
  bmp_.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X1,
                   Adafruit_BMP280::SAMPLING_X8, Adafruit_BMP280::FILTER_X4,
                   Adafruit_BMP280::STANDBY_MS_1);
  return true;
}

void MotionSensor::retryMissing() {
  // Tylko BMP280: bno_.begin() przy braku czujnika blokuje pętlę na ok. 1 s
  if (!bmpReady_) bmpReady_ = beginBaro();
}

bool MotionSensor::readImu(ImuReading& r) {
  if (!bnoReady_) return false;
  // Biblioteka zwraca m/s^2, deg/s i kwaternion w skali 1/16384 (natywne jednostki BNO055)
  imu::Vector<3> a = bno_.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  imu::Vector<3> g = bno_.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  imu::Quaternion q = bno_.getQuat();
  float an = sqrtf(a.x() * a.x() + a.y() * a.y() + a.z() * a.z());
  float qn = sqrtf(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z());
  // Odrzucamy ewidentnie błędne odczyty (zera po zakłóceniu I2C, NaN)
  if (!isfinite(an) || an < 0.2f || an > 150.0f || !isfinite(qn) || qn < 0.5f || qn > 1.5f ||
      !isfinite(g.x()) || !isfinite(g.y()) || !isfinite(g.z())) {
    return false;
  }
  r.ax = a.x(); r.ay = a.y(); r.az = a.z();
  r.gx = g.x(); r.gy = g.y(); r.gz = g.z();
  r.qw = q.w(); r.qx = q.x(); r.qy = q.y(); r.qz = q.z();
  return true;
}

bool MotionSensor::readBaro(BaroReading& r) {
  if (!bmpReady_) return false;
  float t = bmp_.readTemperature();
  float p = bmp_.readPressure();
  if (!isfinite(t) || t < -40 || t > 85 || !isfinite(p) || p < 30000 || p > 120000) return false;
  r.pressurePa = p;
  r.temperatureC = t;
  return true;
}
