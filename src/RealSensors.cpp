#include "RealSensors.h"
#include "Config.h"

void RealSensors::begin() {
  bool hx = load_.begin();
  motion_.begin();
  Serial.printf("[CZUJNIKI] HX711 (SCK=%d, DT=%d): %s\n", Config::HX_SCK, Config::HX_DOUT,
                hx ? "OK" : "BRAK odpowiedzi – sprawdź piny HX_SCK/HX_DOUT w Config.h");
  Serial.printf("[CZUJNIKI] BNO055 (0x28): %s\n", motion_.imuReady() ? "OK" : "BRAK – sprawdź I2C / IMU_RST_PIN");
  if (motion_.baroReady()) Serial.printf("[CZUJNIKI] BMP280: OK (adres 0x%02X)\n", motion_.baroAddress());
  else Serial.println("[CZUJNIKI] BMP280: BRAK (próbowano 0x76 i 0x77)");
}

float RealSensors::loadCountsPerN() const { return Config::LOAD_COUNTS_PER_N; }

bool RealSensors::pollLoad(uint32_t, int32_t& raw) {
  return load_.read(raw);
}

bool RealSensors::pollImu(uint32_t nowMs, ImuReading& out) {
  // Co 5 s próba ponownego uruchomienia BMP280, jeśli nie wstał przy starcie
  if (static_cast<int32_t>(nowMs - nextRetry_) >= 0) {
    nextRetry_ = nowMs + 5000;
    motion_.retryMissing();
  }
  if (static_cast<int32_t>(nowMs - nextImu_) < 0) return false;
  nextImu_ = nowMs + Config::IMU_READ_INTERVAL_MS;
  return motion_.readImu(out);
}

bool RealSensors::pollBaro(uint32_t nowMs, BaroReading& out) {
  if (static_cast<int32_t>(nowMs - nextBaro_) < 0) return false;
  nextBaro_ = nowMs + Config::BARO_READ_INTERVAL_MS;
  return motion_.readBaro(out);
}
