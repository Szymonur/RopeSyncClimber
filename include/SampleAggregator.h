#pragma once
// Zbiera odczyty czujników przychodzące z ich własną częstotliwością i co okres wyjściowy
// (domyślnie 50 ms = 20 Hz) składa z nich jedną próbkę protokołu:
//   - szybsze czujniki (IMU ~100 Hz, BMP280 ~25 Hz, HX711 przy 80 SPS) -> średnia z okna,
//   - kwaternion -> ostatni odczyt z okna (uśrednianie kwaternionów nie jest liniowe, a fuzja BNO055
//     i tak jest już wygładzona),
//   - wolniejsze (HX711 przy 10 SPS) -> powtórzenie ostatniej wartości, bit *_FRESH = 0.
// Trzyma też krótką historię odczytów do wyznaczenia odniesienia (tara, p0, orientacja).
// Bez zależności od Arduino – testowane na komputerze (test/host).

#include <math.h>
#include <string.h>
#include "Protocol.h"

struct ImuReading {
  float ax, ay, az;      // m/s^2, z grawitacją
  float gx, gy, gz;      // deg/s
  float qw, qx, qy, qz;  // orientacja bezwzględna z fuzji
};

struct BaroReading {
  float pressurePa;
  float temperatureC;
};

struct Reference {
  bool loadValid = false;
  int32_t loadTareRaw = 0;
  bool pressureValid = false;
  float p0Pa = 0;
  bool quatValid = false;
  float qw = 1, qx = 0, qy = 0, qz = 0;
  bool tempValid = false;
  float tempC = 0;
  uint32_t atMs = 0;  // czas ESP (millis), od którego obowiązuje
};

class SampleAggregator {
 public:
  // Po takim czasie bez nowego odczytu czujnik uznajemy za niedziałający (bit *_OK = 0)
  uint32_t loadTimeoutMs = 500;
  uint32_t imuTimeoutMs = 200;
  uint32_t baroTimeoutMs = 400;

  explicit SampleAggregator(bool simulated) : simulated_(simulated) {}

  void addLoad(uint32_t ms, int32_t raw) {
    loadSum_ += raw;
    loadCount_++;
    lastLoadOut_ = raw;  // wartość powtarzana, gdy w kolejnym oknie nie będzie nowego odczytu
    lastLoadMs_ = ms;
    hasLoad_ = true;
    loadHist_[loadHistPos_] = raw;
    loadHistPos_ = (loadHistPos_ + 1) % LOAD_HIST;
    if (loadHistLen_ < LOAD_HIST) loadHistLen_++;
  }

  void addImu(uint32_t ms, const ImuReading& r) {
    accSum_[0] += r.ax; accSum_[1] += r.ay; accSum_[2] += r.az;
    gyrSum_[0] += r.gx; gyrSum_[1] += r.gy; gyrSum_[2] += r.gz;
    imuCount_++;
    lastAcc_[0] = r.ax; lastAcc_[1] = r.ay; lastAcc_[2] = r.az;
    lastGyr_[0] = r.gx; lastGyr_[1] = r.gy; lastGyr_[2] = r.gz;
    lastQuat_[0] = r.qw; lastQuat_[1] = r.qx; lastQuat_[2] = r.qy; lastQuat_[3] = r.qz;
    lastImuMs_ = ms;
    hasImu_ = true;
  }

  void addBaro(uint32_t ms, const BaroReading& r) {
    presSum_ += r.pressurePa;
    baroCount_++;
    lastPresOut_ = r.pressurePa;
    lastTempC_ = r.temperatureC;
    lastBaroMs_ = ms;
    hasBaro_ = true;
    presHist_[presHistPos_] = r.pressurePa;
    presHistPos_ = (presHistPos_ + 1) % PRES_HIST;
    if (presHistLen_ < PRES_HIST) presHistLen_++;
  }

  // Początek nowego okna bez wysyłania próbki (np. przy starcie sesji)
  void resetWindow() {
    loadSum_ = 0; loadCount_ = 0;
    memset(accSum_, 0, sizeof(accSum_)); memset(gyrSum_, 0, sizeof(gyrSum_)); imuCount_ = 0;
    presSum_ = 0; baroCount_ = 0;
  }

  void clearHistory() {
    loadHistLen_ = loadHistPos_ = 0;
    presHistLen_ = presHistPos_ = 0;
    hasLoad_ = hasImu_ = hasBaro_ = false;
    resetWindow();
  }

  // Odniesienie z ostatniej ok. 1 s: tara = średnia odczytów HX711, p0 = średnie ciśnienie,
  // orientacja = ostatni kwaternion. Urządzenie powinno wtedy wisieć nieobciążone i nieruchomo.
  void captureReference(uint32_t nowMs, bool load, bool pressure, bool orientation) {
    if (load) {
      ref_.loadValid = loadHistLen_ > 0 && isFresh(nowMs, lastLoadMs_, loadTimeoutMs, hasLoad_);
      if (ref_.loadValid) {
        int64_t sum = 0;
        for (uint8_t i = 0; i < loadHistLen_; i++) sum += loadHist_[i];
        ref_.loadTareRaw = static_cast<int32_t>(sum / loadHistLen_);
      }
    }
    if (pressure) {
      ref_.pressureValid = presHistLen_ > 0 && isFresh(nowMs, lastBaroMs_, baroTimeoutMs, hasBaro_);
      if (ref_.pressureValid) {
        double sum = 0;
        for (uint8_t i = 0; i < presHistLen_; i++) sum += presHist_[i];
        ref_.p0Pa = static_cast<float>(sum / presHistLen_);
      }
      ref_.tempValid = ref_.pressureValid;
      ref_.tempC = lastTempC_;
    }
    if (orientation) {
      float n = sqrtf(lastQuat_[0] * lastQuat_[0] + lastQuat_[1] * lastQuat_[1] +
                      lastQuat_[2] * lastQuat_[2] + lastQuat_[3] * lastQuat_[3]);
      ref_.quatValid = isFresh(nowMs, lastImuMs_, imuTimeoutMs, hasImu_) && n > 0.5f && n < 1.5f;
      if (ref_.quatValid) {
        ref_.qw = lastQuat_[0] / n; ref_.qx = lastQuat_[1] / n;
        ref_.qy = lastQuat_[2] / n; ref_.qz = lastQuat_[3] / n;
      }
    }
    ref_.atMs = nowMs;
  }

  const Reference& reference() const { return ref_; }

  // Zamyka okno i wypełnia próbkę (seq i t_ms ustawia wywołujący)
  void emit(uint32_t nowMs, Proto::WireSample& s) {
    using namespace Proto;
    memset(&s, 0, sizeof(s));
    uint8_t status = simulated_ ? StatusBits::SIMULATED : 0;

    // --- Tensometr ---
    if (loadCount_ > 0) {
      lastLoadOut_ = static_cast<int32_t>(llround(static_cast<double>(loadSum_) / loadCount_));
      status |= StatusBits::LOAD_FRESH;
    }
    if (isFresh(nowMs, lastLoadMs_, loadTimeoutMs, hasLoad_)) {
      status |= StatusBits::LOAD_OK;
      s.load_raw = lastLoadOut_;
    } else {
      status &= ~StatusBits::LOAD_FRESH;
    }

    // --- IMU ---
    if (imuCount_ > 0) {
      for (int i = 0; i < 3; i++) {
        lastAcc_[i] = accSum_[i] / imuCount_;
        lastGyr_[i] = gyrSum_[i] / imuCount_;
      }
      status |= StatusBits::IMU_FRESH;
    }
    if (isFresh(nowMs, lastImuMs_, imuTimeoutMs, hasImu_)) {
      status |= StatusBits::IMU_OK;
      s.ax = toI16(lastAcc_[0], ACCEL_LSB_PER_MS2);
      s.ay = toI16(lastAcc_[1], ACCEL_LSB_PER_MS2);
      s.az = toI16(lastAcc_[2], ACCEL_LSB_PER_MS2);
      s.gx = toI16(lastGyr_[0], GYRO_LSB_PER_DPS);
      s.gy = toI16(lastGyr_[1], GYRO_LSB_PER_DPS);
      s.gz = toI16(lastGyr_[2], GYRO_LSB_PER_DPS);
      float q[4];
      normalized(lastQuat_, q);
      if (ref_.quatValid) {
        // q_wzgl = conj(q_ref) * q
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float rw = ref_.qw, rx = ref_.qx, ry = ref_.qy, rz = ref_.qz;
        q[0] = rw * w + rx * x + ry * y + rz * z;
        q[1] = rw * x - rx * w - ry * z + rz * y;
        q[2] = rw * y + rx * z - ry * w - rz * x;
        q[3] = rw * z - rx * y + ry * x - rz * w;
        status |= StatusBits::REF_OK;
      }
      s.qw = toI16(q[0], QUAT_LSB);
      s.qx = toI16(q[1], QUAT_LSB);
      s.qy = toI16(q[2], QUAT_LSB);
      s.qz = toI16(q[3], QUAT_LSB);
    } else {
      status &= ~StatusBits::IMU_FRESH;
    }

    // --- Barometr ---
    if (baroCount_ > 0) {
      lastPresOut_ = static_cast<float>(presSum_ / baroCount_);
      status |= StatusBits::BARO_FRESH;
    }
    if (isFresh(nowMs, lastBaroMs_, baroTimeoutMs, hasBaro_)) {
      status |= StatusBits::BARO_OK;
      s.pressure_pa = lastPresOut_;
    } else {
      status &= ~StatusBits::BARO_FRESH;
    }

    s.status = status;
    resetWindow();
  }

 private:
  static constexpr uint8_t LOAD_HIST = 10;  // 1 s przy 10 SPS
  static constexpr uint8_t PRES_HIST = 25;  // 1 s przy 25 Hz

  static bool isFresh(uint32_t now, uint32_t last, uint32_t timeout, bool has) {
    return has && static_cast<uint32_t>(now - last) <= timeout;
  }
  static void normalized(const float* in, float* out) {
    float n = sqrtf(in[0] * in[0] + in[1] * in[1] + in[2] * in[2] + in[3] * in[3]);
    if (!(n > 1e-6f)) { out[0] = 1; out[1] = out[2] = out[3] = 0; return; }
    for (int i = 0; i < 4; i++) out[i] = in[i] / n;
  }

  bool simulated_;
  Reference ref_;

  int64_t loadSum_ = 0; uint16_t loadCount_ = 0;
  float accSum_[3] = {0, 0, 0}, gyrSum_[3] = {0, 0, 0}; uint16_t imuCount_ = 0;
  double presSum_ = 0; uint16_t baroCount_ = 0;

  bool hasLoad_ = false, hasImu_ = false, hasBaro_ = false;
  uint32_t lastLoadMs_ = 0, lastImuMs_ = 0, lastBaroMs_ = 0;
  int32_t lastLoadOut_ = 0;
  float lastAcc_[3] = {0, 0, 0}, lastGyr_[3] = {0, 0, 0}, lastQuat_[4] = {1, 0, 0, 0};
  float lastPresOut_ = 0, lastTempC_ = 0;

  int32_t loadHist_[LOAD_HIST] = {0}; uint8_t loadHistPos_ = 0, loadHistLen_ = 0;
  float presHist_[PRES_HIST] = {0}; uint8_t presHistPos_ = 0, presHistLen_ = 0;
};
