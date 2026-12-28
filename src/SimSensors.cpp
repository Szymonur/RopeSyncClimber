#include "SimSensors.h"
#include "Config.h"
#include <math.h>

namespace {
constexpr float PI_F = 3.14159265f;
constexpr float G = 9.81f;
constexpr float MASS_KG = 75.0f;
constexpr float CYCLE_S = 150.0f;
constexpr float STAND_END = 8.0f, CLIMB_END = 70.0f, FALL_END = 72.5f, HANG_END = 85.0f;
constexpr float LOWER_SPEED = 0.4f;
constexpr float START_ALT_ASL = 350.0f;  // wysokość n.p.m. miejsca startu

float climbAlt(float tc) { return 0.15f * tc - 0.25f * sinf(0.6f * tc); }

void quatMul(const float a[4], const float b[4], float out[4]) {
  out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

void axisAngle(float x, float y, float z, float angle, float out[4]) {
  float n = sqrtf(x * x + y * y + z * z);
  float s = sinf(angle / 2) / n;
  out[0] = cosf(angle / 2); out[1] = x * s; out[2] = y * s; out[3] = z * s;
}

// Wektor ze świata do układu czujnika: v_s = conj(q) * v * q
void toSensor(const float q[4], const float v[3], float out[3]) {
  float qc[4] = {q[0], -q[1], -q[2], -q[3]};
  float pv[4] = {0, v[0], v[1], v[2]};
  float t[4], r[4];
  quatMul(qc, pv, t);
  quatMul(t, q, r);
  out[0] = r[1]; out[1] = r[2]; out[2] = r[3];
}
}  // namespace

void SimSensors::restartScenario(uint32_t originMs, uint32_t primeMs) {
  origin_ = originMs;
  nextLoad_ = nextImu_ = nextBaro_ = originMs - primeMs;
}

bool SimSensors::due(uint32_t now, uint32_t& next, uint32_t periodMs) {
  if (static_cast<int32_t>(now - next) < 0) return false;
  next += periodMs;
  // Duże opóźnienie (np. blokada pętli) – nie nadrabiamy serią, tylko wracamy do taktu
  if (static_cast<int32_t>(now - next) > static_cast<int32_t>(2 * periodMs)) next = now + periodMs;
  return true;
}

float SimSensors::noise(float sigma) {
  // Przybliżony rozkład normalny: suma 3 rozkładów jednostajnych (xorshift32)
  float sum = 0;
  for (int i = 0; i < 3; i++) {
    rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
    sum += (rng_ & 0xFFFFFF) / 16777215.0f - 0.5f;
  }
  return sum * 2.0f * sigma;
}

SimSensors::World SimSensors::world(float tAbs) const {
  float t = tAbs < 0 ? -1.0f : fmodf(tAbs, CYCLE_S);  // przed startem: stanie pod ścianą
  const float top = climbAlt(CLIMB_END - STAND_END);
  const float lowerEnd = HANG_END + (top - 3.0f) / LOWER_SPEED;
  World w = {0, 5.0f, G, 0, 0};

  if (t < STAND_END) {
    w.loadN = 5.0f + 0.5f * sinf(0.7f * t);
  } else if (t < CLIMB_END) {
    float tc = t - STAND_END;
    w.altM = climbAlt(tc);
    w.loadN = 15.0f + 8.0f * sinf(0.9f * tc);
    float clip = fmodf(tc, 12.0f);  // wpinka: krótki wyciąg liny
    if (clip < 1.2f) {
      float s = sinf(PI_F * clip / 1.2f);
      w.loadN += 90.0f * s * s;
    }
    w.fUp = G + 0.6f * sinf(1.7f * t) + 0.4f * sinf(3.1f * t);
    w.fx = 0.8f * sinf(1.3f * t);
    w.fy = 0.5f * cosf(1.1f * t);
  } else if (t < FALL_END) {
    float tf = t - CLIMB_END;
    if (tf < 0.7f) {  // swobodny spadek
      w.altM = top - 0.5f * G * tf * tf;
      w.loadN = 10.0f;
      w.fUp = 0.4f;
    } else {          // wyłapanie przez linę
      float tk = tf - 0.7f;
      w.altM = top - 3.0f + 0.6f * expf(-tk / 0.4f) * cosf(2 * PI_F * 1.2f * tk);
      if (tf < 0.75f) {
        w.loadN = 10.0f + (2500.0f - 10.0f) * (tk / 0.05f);
      } else {
        float tp = tf - 0.75f;
        w.loadN = 700.0f + 1800.0f * expf(-tp / 0.35f) * cosf(2 * PI_F * 1.3f * tp);
      }
      if (w.loadN < 0) w.loadN = 0;
      w.fUp = w.loadN / MASS_KG;
      w.fx = 3.0f * expf(-tk / 0.3f) * sinf(9.0f * tk);
    }
  } else if (t < HANG_END) {
    w.altM = top - 3.0f;
    w.loadN = 700.0f + 15.0f * sinf(2.0f * t);
    w.fUp = w.loadN / MASS_KG;
  } else if (t < lowerEnd) {
    w.altM = top - 3.0f - LOWER_SPEED * (t - HANG_END);
    w.loadN = 700.0f + 30.0f * sinf(3.0f * t);
    w.fUp = w.loadN / MASS_KG;
  } else {
    w.loadN = 3.0f;
  }
  return w;
}

void SimSensors::orientation(float tAbs, float q[4]) const {
  float t = tAbs;
  // Montaż urządzenia: obrót 20 stopni wokół pionu (orientacja bezwzględna != względna)
  float mount[4];
  axisAngle(0, 0, 1, 20.0f * PI_F / 180.0f, mount);
  // Kołysanie wspinacza wokół wolno zmieniającej się osi
  float sway[4];
  axisAngle(sinf(0.07f * t), cosf(0.07f * t), 0.4f, 0.2f * sinf(0.4f * t) + 0.08f * sinf(1.3f * t), sway);
  // Obrót przy odpadnięciu
  float tc = tAbs < 0 ? -1.0f : fmodf(tAbs, CYCLE_S);
  float tumbleAngle = 0;
  if (tc >= CLIMB_END && tc < FALL_END) tumbleAngle = 0.9f * sinf(PI_F * (tc - CLIMB_END) / (FALL_END - CLIMB_END));
  float tumble[4];
  axisAngle(1, 0, 0, tumbleAngle, tumble);
  float tmp[4];
  quatMul(mount, sway, tmp);
  quatMul(tmp, tumble, q);
}

bool SimSensors::pollLoad(uint32_t nowMs, int32_t& raw) {
  if (!due(nowMs, nextLoad_, 1000 / Config::HX_RATE_SPS)) return false;
  World w = world(seconds(nowMs));
  raw = TARE_RAW + static_cast<int32_t>(lroundf(w.loadN * COUNTS_PER_N + noise(20.0f)));
  return true;
}

bool SimSensors::pollImu(uint32_t nowMs, ImuReading& r) {
  if (!due(nowMs, nextImu_, Config::IMU_READ_INTERVAL_MS)) return false;
  float t = seconds(nowMs);
  World w = world(t);
  float q[4], qPrev[4];
  orientation(t, q);
  orientation(t - 0.01f, qPrev);

  float fWorld[3] = {w.fx, w.fy, w.fUp};
  float fSensor[3];
  toSensor(q, fWorld, fSensor);
  r.ax = fSensor[0] + noise(0.05f);
  r.ay = fSensor[1] + noise(0.05f);
  r.az = fSensor[2] + noise(0.05f);

  // Prędkość kątowa w układzie czujnika z różnicy orientacji: dq = conj(q_prev) * q
  float qpc[4] = {qPrev[0], -qPrev[1], -qPrev[2], -qPrev[3]};
  float dq[4];
  quatMul(qpc, q, dq);
  const float k = 2.0f / 0.01f * 180.0f / PI_F;
  r.gx = dq[1] * k + noise(0.1f);
  r.gy = dq[2] * k + noise(0.1f);
  r.gz = dq[3] * k + noise(0.1f);

  r.qw = q[0]; r.qx = q[1]; r.qy = q[2]; r.qz = q[3];
  return true;
}

bool SimSensors::pollBaro(uint32_t nowMs, BaroReading& r) {
  if (!due(nowMs, nextBaro_, Config::BARO_READ_INTERVAL_MS)) return false;
  float t = seconds(nowMs);
  World w = world(t);
  float alt = START_ALT_ASL + w.altM;
  // Wzór barometryczny + powolna zmiana pogody + szum BMP280 (~1,5 Pa)
  r.pressurePa = 101325.0f * powf(1.0f - alt / 44330.0f, 5.255f) + 15.0f * sinf(2 * PI_F * t / 1800.0f) + noise(1.5f);
  r.temperatureC = 8.0f + 0.4f * sinf(t / 300.0f);
  return true;
}
